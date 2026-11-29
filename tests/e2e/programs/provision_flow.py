"""UC-020 helper, run INSIDE the robot container: provision a private simulated
32U4 with the real `romi-provision` command line tool (romi_base must not be
holding the port; it is not: this sim is private), then power-cycle the
simulator on the same EEPROM file and read back what the robot announces.

  provision_flow.py NAME UIDHEX EEPROMFILE      (EEPROM file is created)
Prints one JSON line {"exit": code, "output": "...", "persisted": {...}}.
"""
import json
import subprocess
import sys
import tempfile

from romi_link.client import probe_device
from romi_link.transport import SerialMessageTransport
from romi_proto.messages import USB_BAUD
from romi_simtools.sim import SimProcess


def main() -> int:
    name, uid, eeprom = sys.argv[1:4]
    work = tempfile.mkdtemp(prefix="romi_prov_")
    sim = SimProcess(binary="/work/build/linux/sim/romi_sim", workdir=work, no_uart=True,
                     eeprom=eeprom).start()
    try:
        p = subprocess.run([sys.executable, "-m", "romi_link.provision", "--port", sim.usb_path,
                            "--name", name, "--uid", uid], capture_output=True, text=True, timeout=60)
        out = (p.stdout + p.stderr).strip()
    finally:
        sim.stop()
    sim2 = SimProcess(binary="/work/build/linux/sim/romi_sim", workdir=work, no_uart=True,
                      eeprom=eeprom).start()          # a power cycle on the same EEPROM
    try:
        tr = SerialMessageTransport("usb", sim2.usb_path, USB_BAUD)
        tr.open()
        dev = probe_device(tr, 10.0)
        tr.close()
        persisted = {"name": dev.name, "serial": dev.serial} if dev else None
    finally:
        sim2.cleanup()
    print(json.dumps({"exit": p.returncode, "output": out, "persisted": persisted}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
