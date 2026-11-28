"""rclpy implementation of Backend. Imports rclpy: container/Pi only."""
from __future__ import annotations

import asyncio
import threading
from typing import Any, Callable, Dict, Optional

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from romi_interfaces.action import GoTo, Move
from romi_interfaces.msg import Bump, DriveCommand, RomiStatus
from romi_interfaces.srv import Claim, Release
from sensor_msgs.msg import BatteryState, Joy
from std_srvs.srv import Trigger

from . import translate as tr
from .backend import Backend, Timeout, Unavailable

SERVICE_TIMEOUT_S = 5.0
SERVICE_WAIT_S = 2.0
GOAL_ACCEPT_TIMEOUT_S = 5.0
DEFAULT_GOAL_BUDGET_S = 120.0

_STATUS_FIELDS = ("link", "port", "device_name", "device_uid", "estop", "claimed",
                  "claim_owner", "flags", "lost_frames")


def _stamp_to_s(t: Time) -> float:
    return t.sec + t.nanosec * 1e-9


def _fill(msg: Any, values: Dict[str, Any]) -> Any:
    for k, v in values.items():
        setattr(msg, k, v)
    return msg


class RosBackend(Backend):
    def __init__(self, node: Node):
        self.node = node
        self._status: Optional[Dict[str, Any]] = None
        self._odom: Optional[Dict[str, Any]] = None
        self._battery: Optional[float] = None
        self._bump_cb: Optional[Callable[[Dict[str, Any]], None]] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(RomiStatus, "/romi/status", self._on_status, latched)
        node.create_subscription(Odometry, "/romi/odom", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(BatteryState, "/romi/battery", self._on_battery, qos_profile_sensor_data)
        node.create_subscription(Bump, "/romi/bump", self._on_bump, qos_profile_sensor_data)
        self._drive_pub = node.create_publisher(DriveCommand, "/romi/drive", 10)
        self._joy_pub = node.create_publisher(Joy, "/romi/joy", 10)
        self._claim = node.create_client(Claim, "/romi/claim")
        self._release = node.create_client(Release, "/romi/release")
        self._triggers = {n: node.create_client(Trigger, "/romi/" + n)
                          for n in ("stop", "estop", "estop_clear")}
        self._move = ActionClient(node, Move, "/romi/move")
        self._go_to = ActionClient(node, GoTo, "/romi/go_to")

    # ------------------------------------------------------------ subscriptions

    def _on_status(self, m: RomiStatus) -> None:
        self._status = {f: getattr(m, f) for f in _STATUS_FIELDS}

    def _on_odom(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        self._odom = {"x": m.pose.pose.position.x, "y": m.pose.pose.position.y,
                      "yaw": tr.yaw_from_quaternion(q.z, q.w, q.x, q.y),
                      "vx": m.twist.twist.linear.x, "omega": m.twist.twist.angular.z}

    def _on_battery(self, m: BatteryState) -> None:
        self._battery = float(m.voltage)

    def _on_bump(self, m: Bump) -> None:
        cb, loop = self._bump_cb, self._loop
        if cb and loop:
            d = {"kind": m.kind, "count": m.count, "peak": m.peak}
            try:
                loop.call_soon_threadsafe(cb, d)
            except RuntimeError:   # loop closed during shutdown
                self._bump_cb = None

    def snapshot(self):
        return self._status, self._odom, self._battery

    def set_bump_listener(self, cb) -> None:
        self._loop = asyncio.get_running_loop()
        self._bump_cb = cb

    # ------------------------------------------------------------------ topics

    def publish_drive(self, drive: Dict[str, Any]) -> None:
        self._drive_pub.publish(_fill(DriveCommand(), drive))

    def publish_joy(self, joy: Dict[str, Any]) -> None:
        m = Joy()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.axes = joy["axes"]
        m.buttons = joy["buttons"]
        self._joy_pub.publish(m)

    # ---------------------------------------------------------------- services

    async def _await(self, rfut, timeout: float):
        """Await an rclpy future from the asyncio loop."""
        loop = asyncio.get_running_loop()
        afut: asyncio.Future = loop.create_future()

        def settle(f):
            if afut.done():
                return
            exc = f.exception()
            if exc is not None:
                afut.set_exception(exc)
            else:
                afut.set_result(f.result())

        def done(f):
            try:
                loop.call_soon_threadsafe(settle, f)
            except RuntimeError:
                pass   # loop closed (shutdown): never let this kill the spin thread
        rfut.add_done_callback(done)
        try:
            return await asyncio.wait_for(afut, timeout)
        except asyncio.TimeoutError:
            raise Timeout("no answer from romi_base")

    async def _call(self, client, req):
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=0.0):
            # give discovery a moment, without blocking the loop
            for _ in range(int(SERVICE_WAIT_S / 0.1)):
                await asyncio.sleep(0.1)
                if client.service_is_ready():
                    break
            else:
                raise Unavailable("%s is not available (romi_base not running?)" % client.srv_name)
        return await self._await(client.call_async(req), SERVICE_TIMEOUT_S)

    async def claim(self, req: Dict[str, Any]) -> Dict[str, Any]:
        r = await self._call(self._claim, _fill(Claim.Request(), req))
        return {"granted": r.granted, "token": r.token, "lease_expires": _stamp_to_s(r.lease_expires),
                "holder": r.holder, "message": r.message}

    async def release(self, token: str) -> Dict[str, Any]:
        r = await self._call(self._release, _fill(Release.Request(), {"token": token}))
        return {"success": r.success, "message": r.message}

    async def trigger(self, name: str) -> Dict[str, Any]:
        r = await self._call(self._triggers[name], Trigger.Request())
        return {"success": r.success, "message": r.message}

    # ----------------------------------------------------------------- actions

    async def _run_action(self, client: ActionClient, goal_msg, timeout_s: float, fields) -> Dict[str, Any]:
        if not client.server_is_ready():
            for _ in range(int(SERVICE_WAIT_S / 0.1)):
                await asyncio.sleep(0.1)
                if client.server_is_ready():
                    break
            else:
                raise Unavailable("action server not available (romi_base not running?)")
        handle = await self._await(client.send_goal_async(goal_msg), GOAL_ACCEPT_TIMEOUT_S)
        if not handle.accepted:
            return {"reason": tr.REASON_NAMES_INV["rejected"], "message": "goal rejected"}
        budget = (timeout_s + 10.0) if timeout_s > 0 else DEFAULT_GOAL_BUDGET_S
        try:
            res = await self._await(handle.get_result_async(), budget)
        except (asyncio.CancelledError, Timeout):
            handle.cancel_goal_async()   # HTTP client went away, or we gave up
            raise
        r = res.result
        out = {"reason": r.reason, "message": r.message}
        out.update({f: getattr(r, f) for f in fields})
        return out

    async def move(self, goal: Dict[str, Any]) -> Dict[str, Any]:
        return await self._run_action(self._move, _fill(Move.Goal(), goal), goal["timeout"],
                                      ("distance", "rotation"))

    async def go_to(self, goal: Dict[str, Any]) -> Dict[str, Any]:
        return await self._run_action(self._go_to, _fill(GoTo.Goal(), goal), goal["timeout"],
                                      ("x", "y", "yaw"))


class GatewayNode(Node):
    """Declares the gateway parameters (docs/design/gateway-api.md)."""

    def __init__(self, name: str = "romi_web_gateway", **kw):
        super().__init__(name, **kw)
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("web_root", "")
        self.declare_parameter("camera_url", "")
        self.declare_parameter("max_expiry_ms", 1000)
        self.declare_parameter("claim_lease_s", 3.0)

    def p(self, name: str):
        return self.get_parameter(name).value


def start_spinning(node: Node) -> MultiThreadedExecutor:
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, name="rclpy-spin", daemon=True).start()
    return ex
