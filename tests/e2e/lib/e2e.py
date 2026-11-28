"""Helpers of the end-to-end tests that run INSIDE the test-client container
(the ``tester`` service of compose/docker-compose.yml): a ROS 2 client node on
the stack's ROS domain, and a client of the simulator's TCP control/truth channel
(ground truth). Nothing here starts or stops the stack.

The tester is a second container: it reaches ``romi_base`` only over DDS and the
simulator only over TCP (``ROMI_SIM_CONTROL``, default ``robot:7777``), exactly as
a ROS machine other than the robot would (UC-010).
"""
from __future__ import annotations

import math
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from romi_interfaces.msg import RomiStatus
from romi_interfaces.srv import Claim, Release
from romi_proto.messages import FastFlag
from romi_simtools.sim import SimError, TruthFeed, _LineSocket

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Move/GoTo result reasons (romi_interfaces) and action_msgs/GoalStatus.
DONE, STOP, TIMEOUT, ESTOP, ABORTED, REJECTED = 0, 1, 2, 3, 4, 5
STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6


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


def sim_address() -> tuple:
    host, _, port = os.environ.get("ROMI_SIM_CONTROL", "robot:7777").rpartition(":")
    return host, int(port)


class SimControl:
    """The simulator's control channel over TCP (docs/design/sim-control-protocol.md)."""

    def __init__(self, host: Optional[str] = None, port: Optional[int] = None):
        h, p = sim_address()
        self.host, self.port = host or h, port or p
        self._ctl = _LineSocket(self.host, self.port)
        self._id = 0
        self._lock = threading.Lock()

    def command(self, cmd: str, **params: Any) -> Dict[str, Any]:
        with self._lock:
            self._id += 1
            rid = self._id
            self._ctl.send({"id": rid, "cmd": cmd, **params})
            end = time.monotonic() + 5.0
            while True:
                msg = self._ctl.readline(max(0.0, end - time.monotonic()))
                if msg is None:
                    raise SimError(f"no reply to {cmd}")
                if msg.get("id") == rid:
                    if not msg.get("ok"):
                        raise SimError(f"{cmd}: {msg.get('error')}")
                    return msg

    def state(self) -> Dict[str, Any]:
        return self.command("state")["state"]

    def truth_feed(self, rate_hz: float = 50.0) -> TruthFeed:
        return TruthFeed(self.host, self.port, rate_hz)

    def corrupt(self, rate: float, port: str = "usb", direction: str = "both") -> None:
        self.command("corrupt", port=port, dir=direction, rate=rate)

    def link_close(self, port: str = "both") -> None:
        """Hang up a serial port; "both" = USB and UART (the stack runs romi_base in
        link_mode auto, which fails over to the other port if only one drops)."""
        for p in (("usb", "uart") if port == "both" else (port,)):
            self.command("link_close", port=p)

    def link_open(self, port: str = "both") -> None:
        for p in (("usb", "uart") if port == "both" else (port,)):
            self.command("link_open", port=p)

    def stall(self, wheel: str = "both", on: bool = True) -> None:
        self.command("stall", wheel=wheel, on=on)

    def push(self, **kw: Any) -> None:
        self.command("push", **kw)

    def faults_clear(self) -> None:
        self.command("faults_clear")

    def close(self) -> None:
        self._ctl.close()


class Topic:
    def __init__(self) -> None:
        self.msgs: List[Any] = []

    def __call__(self, m) -> None:
        self.msgs.append(m)

    @property
    def last(self):
        return self.msgs[-1] if self.msgs else None


class Stack:
    """A ROS client of the running stack plus its simulator control."""

    def __init__(self, name: str = "romi_e2e_client"):
        self.sim = SimControl()
        self.client = Node(name)
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(self.client)
        self._spin = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin.start()
        self._clis: Dict[Any, Any] = {}
        self._acs: Dict[Any, ActionClient] = {}
        self._renewers: List[threading.Event] = []
        self.status = Topic()
        self.client.create_subscription(RomiStatus, "/romi/status", self.status, LATCHED)

    # --- ROS conveniences ---------------------------------------------------

    def sub(self, typ, topic, qos=qos_profile_sensor_data) -> Topic:
        t = Topic()
        self.client.create_subscription(typ, topic, t, qos)
        return t

    def pub(self, typ, topic, depth: int = 10):
        """A publisher, returned once romi_base's subscription has matched (a
        message sent before discovery completes is lost; across containers on a
        loaded machine that can take more than a second)."""
        p = self.client.create_publisher(typ, topic, depth)
        wait_for(lambda: p.get_subscription_count() > 0, 30, f"{topic} subscriber to match")
        return p

    def call(self, typ, name, req, timeout: float = 15.0):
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
        assert ac.wait_for_server(15.0), f"action {name} not available"
        fb: List[Any] = []
        gf = ac.send_goal_async(goal, feedback_callback=lambda m: fb.append(m.feedback))
        wait_for(gf.done, 15.0, "goal response")
        gh = gf.result()
        assert gh.accepted
        gh.result_future = gh.get_result_async()
        return gh, fb

    def result(self, gh, timeout: float = 60.0):
        wait_for(gh.result_future.done, timeout, "action result")
        r = gh.result_future.result()
        return r.status, r.result

    def claim(self, owner: str = "e2e", lease: float = 5.0, token: str = ""):
        return self.call(Claim, "/romi/claim",
                         Claim.Request(owner=owner, lease_s=float(lease), token=token))

    def release(self, token: str):
        return self.call(Release, "/romi/release", Release.Request(token=token))

    def keep_claim(self, owner: str = "e2e", lease: float = 4.0) -> str:
        """Claim the robot and renew the lease from a thread until
        ``drop_claims``; returns the token."""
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
        self._tokens = getattr(self, "_tokens", []) + [token]
        return token

    def drop_claims(self) -> None:
        for ev in self._renewers:
            ev.set()
        self._renewers = []
        for tok in getattr(self, "_tokens", []):
            try:
                self.release(tok)
            except Exception:  # noqa: BLE001
                pass
        self._tokens = []

    # --- link state and truth -----------------------------------------------

    def wait_connected(self, timeout: float = 60.0) -> None:
        """Link CONNECTED, telemetry flowing, the 32U4's gyro calibration done."""
        def up():
            s = self.status.last
            return (s is not None and s.link == RomiStatus.LINK_CONNECTED and
                    s.flags & int(FastFlag.CONFIGURED) and
                    not s.flags & int(FastFlag.GYRO_CALIBRATING))
        wait_for(up, timeout, "link CONNECTED, configured, gyro calibration done")

    def truth(self) -> Dict[str, Any]:
        return self.sim.state()

    def settle(self, timeout: float = 20.0, eps: float = 0.003) -> Dict[str, Any]:
        """Wait until the true wheel speeds are ~0 and stay so; return the truth."""
        def still():
            s = self.truth()
            return abs(s["vl"]) < eps and abs(s["vr"]) < eps
        wait_for(still, timeout, "wheels at rest")
        time.sleep(0.5)             # the wheels swing back past zero for ~0.3 s after a stop
        wait_for(still, timeout, "wheels at rest after the swing-back")
        return self.truth()

    def close(self) -> None:
        self.drop_claims()
        for ac in self._acs.values():
            ac.destroy()
        self.executor.shutdown()
        self._spin.join(5)
        self.client.destroy_node()
        self.sim.close()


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
            v = float(v)
        setattr(g, k, v)
    return g
