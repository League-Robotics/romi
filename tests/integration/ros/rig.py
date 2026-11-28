"""Harness for the level-4 simulated-robot tests (spec 16): the real firmware
inside the real-time ``romi_sim`` process (ptys), the real ``romi_base`` node as
a separate process, and an rclpy test client in this process.

Everything runs in ONE container (a pty symlink dangles in another one).
"""
from __future__ import annotations

import math
import os
import signal
import subprocess
import threading
import time
from typing import Any, Callable, Dict, List, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from romi_interfaces.msg import RomiStatus
from romi_interfaces.srv import Claim
from romi_proto.messages import FastFlag
from romi_simtools.sim import SimProcess, find_sim_binary

# Several ROS test processes share one container (and its multicast): a domain
# of our own keeps us from disturbing, or being disturbed by, the others.
DOMAIN_ID = 20 + os.getpid() % 60
os.environ["ROS_DOMAIN_ID"] = str(DOMAIN_ID)
# Containers have near-identical pids, so two of these runs on one docker network
# can share a domain by chance. Everything here runs in ONE container, so confine
# discovery to it (scripts/tests.d/65-ros-sim.sh sets this for every process too).
os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wait_for(cond: Callable[[], Any], timeout: float = 10.0, what: str = "condition",
             period: float = 0.02):
    end = time.monotonic() + timeout
    while True:
        v = cond()
        if v:
            return v
        if time.monotonic() > end:
            raise AssertionError(f"timed out after {timeout:.1f}s waiting for {what}")
        time.sleep(period)


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Topic:
    """Collects the messages of one subscription."""

    def __init__(self) -> None:
        self.msgs: List[Any] = []

    def __call__(self, m) -> None:
        self.msgs.append(m)

    @property
    def last(self):
        return self.msgs[-1] if self.msgs else None


class Rig:
    """One simulated robot + one romi_base + one ROS client node."""

    def __init__(self, link_mode: str = "usb", node_params: Optional[Dict[str, Any]] = None,
                 sim_options: Optional[Dict[str, Any]] = None, start_node: bool = True,
                 connect: bool = True, use_launch: bool = False):
        self.link_mode = link_mode
        self.node_params = dict(node_params or {})
        self.sim = SimProcess(binary=find_sim_binary(), **(sim_options or {}))
        self.sim.start()
        self.node_proc: Optional[subprocess.Popen] = None
        self._node_log = None
        self._extra_procs: List[subprocess.Popen] = []
        self._renewers: List[threading.Event] = []
        self.use_launch = use_launch

        self.client = Node("romi_it_client")
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(self.client)
        self._spin = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin.start()
        self._clis: Dict[Any, Any] = {}
        self._acs: Dict[Any, ActionClient] = {}
        self.status = Topic()
        self.client.create_subscription(RomiStatus, "/romi/status", self.status, LATCHED)
        self.feed = self.sim.truth_feed(rate_hz=50)

        if start_node:
            self.start_node()
            if connect:
                self.wait_connected()

    # --- processes --------------------------------------------------------

    def _node_cmd(self) -> List[str]:
        params = {"link_mode": self.link_mode, "usb_port": self.sim.usb_path,
                  "uart_port": self.sim.uart_path}
        params.update(self.node_params)
        if self.use_launch:
            return ["ros2", "launch", "romi_base", "romi_base.launch.py"] + [
                f"{k}:={v}" for k, v in params.items()
                if k in ("link_mode", "usb_port", "uart_port")]
        cmd = ["ros2", "run", "romi_base", "romi_base", "--ros-args"]
        for k, v in params.items():
            if isinstance(v, bool):
                v = str(v).lower()
            cmd += ["-p", f"{k}:={v}"]
        return cmd

    def start_node(self) -> None:
        self._node_log = open(self.sim.workdir / "romi_base.log", "wb")
        self.node_proc = subprocess.Popen(self._node_cmd(), stdout=self._node_log,
                                          stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                          start_new_session=True)

    def stop_node(self, timeout: float = 5.0) -> None:
        p = self.node_proc
        if p is None:
            return
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
                p.wait(timeout)
            except Exception:
                pass
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait(5)
        self.node_proc = None

    def node_log(self) -> str:
        try:
            return (self.sim.workdir / "romi_base.log").read_text(errors="replace")
        except OSError:
            return ""

    def keep_claim(self, owner: str = "alice", lease: float = 3.0) -> str:
        """Claim the robot and renew the lease from a background thread (until
        the rig closes or ``stop_renewing``). Returns the token."""
        r = self.claim(owner, lease)
        assert r.granted, r.message
        token = r.token
        stop = threading.Event()
        self._renewers.append(stop)

        def run():
            while not stop.wait(lease / 3.0):
                try:
                    self.claim(owner, lease, token)
                except Exception:  # noqa: BLE001
                    pass
        threading.Thread(target=run, daemon=True).start()
        return token

    def close(self) -> None:
        for ev in self._renewers:
            ev.set()
        for p in self._extra_procs:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except Exception:
                    pass
                p.wait(5)
        self.stop_node()
        try:
            self.feed.close()
        except Exception:
            pass
        self.executor.shutdown()
        self._spin.join(5)
        self.client.destroy_node()
        self.sim.cleanup()

    # --- ROS conveniences -------------------------------------------------

    def sub(self, typ, topic, qos=qos_profile_sensor_data) -> Topic:
        t = Topic()
        self.client.create_subscription(typ, topic, t, qos)
        return t

    def pub(self, typ, topic, depth: int = 10):
        """A publisher, returned once romi_base's subscription has matched (a
        message sent before discovery completes is lost, which on a loaded machine
        can take a while)."""
        p = self.client.create_publisher(typ, topic, depth)
        wait_for(lambda: p.get_subscription_count() > 0, 15, f"{topic} subscriber to match")
        return p

    def call(self, typ, name, req, timeout: float = 10.0):
        key = (typ, name)
        if key not in self._clis:
            self._clis[key] = self.client.create_client(typ, name)
        cli = self._clis[key]
        assert cli.wait_for_service(timeout), f"service {name} not available"
        fut = cli.call_async(req)
        wait_for(fut.done, timeout, f"reply of {name}")
        return fut.result()

    def goal(self, typ, name, goal):
        """Send an action goal; returns (goal_handle, feedback list)."""
        if (typ, name) not in self._acs:
            self._acs[(typ, name)] = ActionClient(self.client, typ, name)
        ac = self._acs[(typ, name)]
        assert ac.wait_for_server(10.0), f"action {name} not available"
        fb: List[Any] = []
        gf = ac.send_goal_async(goal, feedback_callback=lambda m: fb.append(m.feedback))
        wait_for(gf.done, 10.0, "goal response")
        gh = gf.result()
        assert gh.accepted
        gh.result_future = gh.get_result_async()
        return gh, fb

    def result(self, gh, timeout: float = 30.0):
        """Wait for a goal's result; returns (status, result)."""
        wait_for(gh.result_future.done, timeout, "action result")
        r = gh.result_future.result()
        return r.status, r.result

    def claim(self, owner: str = "alice", lease: float = 5.0, token: str = ""):
        return self.call(Claim, "/romi/claim",
                         Claim.Request(owner=owner, lease_s=float(lease), token=token))

    # --- connection and truth ---------------------------------------------

    def wait_connected(self, timeout: float = 30.0, ready: bool = True) -> None:
        """Link CONNECTED and (ready) the 32U4's gyro calibration finished."""
        wait_for(lambda: self.status.last is not None and
                 self.status.last.link == RomiStatus.LINK_CONNECTED,
                 timeout, "status link CONNECTED")
        if ready:
            # flags are 0 until the first telemetry frame; CONFIGURED marks a real one.
            def up():
                s = self.status.last
                return (s.link == RomiStatus.LINK_CONNECTED and
                        s.flags & int(FastFlag.CONFIGURED) and
                        not s.flags & int(FastFlag.GYRO_CALIBRATING))
            wait_for(up, timeout, "telemetry flowing and gyro calibration done")

    def truth(self) -> Dict[str, Any]:
        return self.sim.state()

    def settle(self, timeout: float = 15.0, eps: float = 0.003) -> Dict[str, Any]:
        """Wait until the true wheel speeds are ~0, then return the truth."""
        def still():
            s = self.truth()
            return abs(s["vl"]) < eps and abs(s["vr"]) < eps
        wait_for(still, timeout, "wheels at rest")
        time.sleep(0.4)             # swing-back past zero for ~0.3 s after a stop
        return self.truth()


# --- goal builders and shared constants ------------------------------------

def move_goal(token: str = "", **kw):
    from romi_interfaces.action import Move
    g = Move.Goal()
    g.claim_token = token
    for k, v in kw.items():
        if isinstance(getattr(g, k), float):
            v = float(v)               # an int in a float field aborts the C converter
        setattr(g, k, v)
    return g


def goto_goal(token: str = "", **kw):
    from romi_interfaces.action import GoTo
    g = GoTo.Goal()
    g.claim_token = token
    for k, v in kw.items():
        if isinstance(getattr(g, k), float):
            v = float(v)               # an int in a float field aborts the C converter
        setattr(g, k, v)
    return g


# Reason codes of the Move/GoTo results (romi_interfaces).
DONE, STOP, TIMEOUT, ESTOP, ABORTED, REJECTED = 0, 1, 2, 3, 4, 5
# action_msgs/GoalStatus
STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6

TRACK_M = 0.141


# --- streaming helpers (jog topics) -------------------------------------------

def stream(robot, pub, make, seconds, hz=20.0, until_moving=True):
    """Publish ``make()`` at ``hz``; return the truth samples taken every ~0.1 s.

    With ``until_moving`` the stream first runs (up to 8 s) until the robot reacts,
    THEN for ``seconds`` more: a fresh publisher can take a while to be matched by
    the node on a loaded machine and early messages are lost, so the timing is tied
    to the robot's behaviour. (Speeds must be judged DURING the stream: a jog
    expires right after the last publish.)"""
    samples = []
    n = 0
    if until_moving:
        end = time.monotonic() + 8.0
        while time.monotonic() < end:
            pub.publish(make())
            time.sleep(1.0 / hz)
            s = robot.truth()
            if abs(s["vl"]) + abs(s["vr"]) > 0.02:
                break
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pub.publish(make())
        n += 1
        if n % int(hz / 10) == 0:
            samples.append(robot.truth())
        time.sleep(1.0 / hz)
    return samples


def reached(samples, key):
    """The highest speed seen while streaming. A loaded machine can delay
    publishes past a jog's expiry and so interrupt the ramp, so judge what the
    wheels reached (the ramp-up overshoots ~25%), not a fixed instant."""
    return max(x[key] for x in samples)




def stream_until_logged(robot, pub, make, text, hz=20.0, timeout=10.0):
    """Publish until the node's log shows ``text`` (a refusal it must have logged)."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        pub.publish(make())
        time.sleep(1.0 / hz)
        if text in robot.node_log():
            return
    raise AssertionError(f"node never logged {text!r}:\n{robot.node_log()[-1500:]}")
