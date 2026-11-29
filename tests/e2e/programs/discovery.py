"""UC-018 / UC-020 helper, run INSIDE the robot container: a private simulated
32U4 (own ptys, EEPROM and control port) with only the requested serial port(s),
and a private romi_base in link_mode auto on a separate ROS domain, so the main
stack is untouched. Prints one JSON line: the link, port and identity romi_base
reports once connected.

  discovery.py --only usb|uart|both [--eeprom FILE] [--keep-sim]
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

DOMAIN = os.environ.get("ROMI_DISCOVERY_DOMAIN", "209")
os.environ["ROS_DOMAIN_ID"] = DOMAIN
sys.path.insert(0, "/work/tests/e2e/lib")

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from romi_interfaces.msg import RomiStatus  # noqa: E402
from romi_simtools.sim import SimProcess  # noqa: E402

from e2e import LATCHED, wait_for  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=["usb", "uart", "both"], default="both")
    ap.add_argument("--eeprom", default=None)
    args = ap.parse_args()
    work = tempfile.mkdtemp(prefix="romi_disc_")
    sim = SimProcess(binary="/work/build/linux/sim/romi_sim", workdir=work,
                     no_usb=args.only == "uart", no_uart=args.only == "usb",
                     eeprom=args.eeprom).start()
    node_log = open(os.path.join(work, "romi_base.log"), "wb")
    base = subprocess.Popen(
        ["ros2", "run", "romi_base", "romi_base", "--ros-args", "-p", "link_mode:=auto",
         "-p", f"usb_port:={sim.usb_path or '/nonexistent/usb'}",
         "-p", f"uart_port:={sim.uart_path or '/nonexistent/uart'}"],
        stdout=node_log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = Node("romi_discovery_probe")
    last = []
    node.create_subscription(RomiStatus, "/romi/status", last.append, LATCHED)
    try:
        def connected():
            rclpy.spin_once(node, timeout_sec=0.1)
            return last and last[-1].link == RomiStatus.LINK_CONNECTED
        wait_for(connected, 60, "romi_base to connect", period=0.0)
        s = last[-1]
        print(json.dumps({"link": int(s.link), "port": s.port, "device_name": s.device_name,
                          "device_uid": s.device_uid}))
        return 0
    except AssertionError as e:
        print(json.dumps({"error": str(e), "last": int(last[-1].link) if last else None,
                          "log": open(os.path.join(work, "romi_base.log"), errors="replace").read()[-800:]}))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(base.pid, signal.SIGINT)
            base.wait(8)
        except Exception:  # noqa: BLE001
            os.killpg(base.pid, signal.SIGKILL)
        sim.cleanup()


if __name__ == "__main__":
    sys.exit(main())
