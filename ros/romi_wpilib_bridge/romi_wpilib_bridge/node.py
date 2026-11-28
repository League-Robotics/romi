"""ROS node of the WPILib bridge.

Hosts the HALSim WebSocket *server* that a RobotPy program in simulation mode
connects to (``robotpy sim --ws-client``), and translates between the program
and ``romi_base``. All protocol and mapping logic is in ``halsim.BridgeCore``;
this file owns the sockets, the clock, the claim and the ROS plumbing.

While a program is connected the node claims the robot (spec section 10),
renews the lease, and releases it on disconnect. A refused claim means another
driver has the robot: the program is told it is disabled and the claim is
retried. Wheel commands are resent at ``resend_hz`` with an expiry of
``expiry_factor`` periods while enabled; ``/romi/stop`` is called when enabled
turns off.
"""
from __future__ import annotations

import asyncio
import threading
import time
from typing import Optional

from .halsim import BridgeConfig, BridgeCore, LED_BIT_GREEN  # noqa: F401  (LED bits documented there)


class _WsServer:
    """aiohttp WebSocket server on its own thread and event loop."""

    def __init__(self, core: BridgeCore, lock: threading.Lock, host: str, port: int,
                 uri: str, heartbeat_s: float, log):
        self._core, self._lock, self._log = core, lock, log
        self._host, self._port, self._uri, self._hb = host, port, uri, heartbeat_s
        self._active = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread = threading.Thread(target=self._run, name="halsim-ws", daemon=True)
        self._started = threading.Event()
        self.error: Optional[BaseException] = None

    def start(self, timeout: float = 5.0) -> None:
        self._thread.start()
        if not self._started.wait(timeout) or self.error:
            raise RuntimeError("HALSim WebSocket server did not start: %r" % (self.error,))

    def stop(self) -> None:
        if self._loop is not None:
            self._loop.call_soon_threadsafe(self._loop.stop)
            self._thread.join(timeout=3.0)

    def _run(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._serve())
            self._started.set()
            self._loop.run_forever()
        except BaseException as exc:  # noqa: BLE001 - reported to start()
            self.error = exc
            self._started.set()

    async def _serve(self) -> None:
        from aiohttp import web
        app = web.Application()
        app.router.add_get(self._uri, self._handler)
        runner = web.AppRunner(app, handle_signals=False)
        await runner.setup()
        await web.TCPSite(runner, self._host, self._port).start()
        self._runner = runner

    async def _handler(self, request):
        from aiohttp import WSMsgType, web
        if self._active is not None:
            return web.Response(status=409, text="a program is already connected")
        ws = web.WebSocketResponse(heartbeat=self._hb, max_msg_size=1 << 20)
        await ws.prepare(request)
        self._active = ws
        with self._lock:
            self._core.on_connect()
        self._log.info("WPILib program connected from %s" % (request.remote,))
        sender = asyncio.ensure_future(self._sender(ws))
        try:
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    try:
                        with self._lock:
                            self._core.on_text(msg.data)
                    except ValueError as exc:
                        self._log.warning("bad HALSim frame ignored: %s" % exc)
                elif msg.type in (WSMsgType.ERROR, WSMsgType.CLOSE):
                    break
        finally:
            sender.cancel()
            with self._lock:
                self._core.on_disconnect()
            self._active = None
            self._log.info("WPILib program disconnected")
        return ws

    async def _sender(self, ws) -> None:
        while not ws.closed:
            with self._lock:
                frames = self._core.pending_messages()
            for f in frames:
                await ws.send_str(f)
            await asyncio.sleep(0.02)


def create_node(args=None):
    """Initialise rclpy (if needed) and return a BridgeNode. Tests use this."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from romi_interfaces.msg import Encoders, Leds, RomiStatus, WheelCommand
    from romi_interfaces.srv import Claim, Release
    from sensor_msgs.msg import Imu, Joy
    from std_msgs.msg import UInt8MultiArray
    from std_srvs.srv import SetBool, Trigger

    class BridgeNode(Node):
        def __init__(self, cli_args=None):
            super().__init__("romi_wpilib_bridge", cli_args=cli_args)
            p = self.declare_parameter
            host = p("host", "0.0.0.0").value
            port = int(p("port", 3300).value)
            uri = p("uri", "/wpilibws").value
            cfg = BridgeConfig(
                max_wheel_speed=float(p("max_wheel_speed", 0.5).value),
                resend_hz=float(p("resend_hz", 20.0).value),
                expiry_factor=float(p("expiry_factor", 3.0).value),
                right_motor_inverted=bool(p("right_motor_inverted", True).value),
                autonomous=bool(p("autonomous", False).value),
                test=bool(p("test", False).value))
            self._owner = p("owner", "wpilib").value
            self._lease_s = float(p("claim_lease_s", 3.0).value)
            hb = float(p("heartbeat_s", 1.0).value)
            self._lock = threading.Lock()
            self.core = BridgeCore(cfg)
            self.core.operator_enable = bool(p("auto_enable", True).value)

            self._token: Optional[str] = None
            self._claim_pending = False
            self._granted_at = 0.0
            self._next_claim = 0.0
            self._claim_prev = None  # last refusal holder, for logging

            self._wheel_pub = self.create_publisher(WheelCommand, "/romi/wheel_cmd", 10)
            self._led_pub = self.create_publisher(Leds, "/romi/leds", 10)
            self._claim_cli = self.create_client(Claim, "/romi/claim")
            self._release_cli = self.create_client(Release, "/romi/release")
            self._stop_cli = self.create_client(Trigger, "/romi/stop")
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Encoders, "/romi/encoders", self._on_encoders, qos_profile_sensor_data)
            self.create_subscription(Imu, "/romi/imu", self._on_imu, qos_profile_sensor_data)
            self.create_subscription(UInt8MultiArray, "/romi/buttons", self._on_buttons, qos_profile_sensor_data)
            self.create_subscription(Joy, "/romi/joy", self._on_joy, qos_profile_sensor_data)
            self.create_subscription(RomiStatus, "/romi/status", self._on_status, latched)
            self.create_service(SetBool, "~/enable", self._on_enable)
            self.create_timer(1.0 / cfg.resend_hz, self._tick)

            self._server = _WsServer(self.core, self._lock, host, port, uri, hb, self.get_logger())
            self._server.start()
            self.get_logger().info("HALSim WebSocket server on ws://%s:%d%s" % (host, port, uri))

        # -- subscriptions ----------------------------------------------------
        def _now(self) -> float:
            return time.monotonic()

        def _on_encoders(self, m):
            with self._lock:
                self.core.set_encoders(self._now(), m.left_count, m.right_count)

        def _on_imu(self, m):
            g, a = m.angular_velocity, m.linear_acceleration
            with self._lock:
                self.core.set_imu(self._now(), (g.x, g.y, g.z), (a.x, a.y, a.z))

        def _on_buttons(self, m):
            d = list(m.data) + [0, 0, 0]
            with self._lock:
                self.core.set_buttons(d[0], d[1], d[2])

        def _on_joy(self, m):
            with self._lock:
                self.core.set_joy(m.axes, m.buttons)

        def _on_status(self, m):
            with self._lock:
                self.core.set_link(m.link == RomiStatus.LINK_CONNECTED, bool(m.estop))

        def _on_enable(self, req, res):
            with self._lock:
                self.core.operator_enable = bool(req.data)
            res.success = True
            res.message = "enabled" if req.data else "disabled"
            return res

        # -- claim ------------------------------------------------------------
        def _claim(self, now: float) -> None:
            if self._claim_pending or not self._claim_cli.service_is_ready():
                return
            renewing = self._token is not None
            if renewing and now < self._granted_at + self._lease_s / 3.0:
                return
            if not renewing and now < self._next_claim:
                return
            req = Claim.Request()
            req.owner, req.lease_s, req.token = self._owner, float(self._lease_s), self._token or ""
            self._claim_pending = True
            fut = self._claim_cli.call_async(req)
            fut.add_done_callback(lambda f, t=now, r=renewing: self._claim_done(f, t, r))

        def _claim_done(self, fut, t0: float, renewing: bool) -> None:
            self._claim_pending = False
            try:
                res = fut.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning("claim call failed: %s" % exc)
                res = None
            if res is not None and res.granted:
                self._token, self._granted_at = res.token, t0
                with self._lock:
                    self.core.set_claim(True)
                return
            if self._token is not None or res is not None:
                holder = res.holder if res is not None else "?"
                if holder != self._claim_prev:
                    self.get_logger().warning("claim refused (holder %r): reporting disabled" % holder)
                self._claim_prev = holder
            self._token = None
            self._next_claim = self._now() + 1.0
            with self._lock:
                self.core.set_claim(False)

        def _release(self) -> None:
            token, self._token = self._token, None
            with self._lock:
                self.core.set_claim(False)
            if token is None:
                return
            req = Release.Request()
            req.token = token
            if self._release_cli.service_is_ready():
                self._release_cli.call_async(req)

        # -- timer ------------------------------------------------------------
        def _tick(self) -> None:
            now = self._now()
            with self._lock:
                connected = self.core.connected
            if connected:
                if self._token is not None and now > self._granted_at + self._lease_s:
                    self._token = None  # lease lapsed without a renewal
                    with self._lock:
                        self.core.set_claim(False)
                self._claim(now)
            with self._lock:
                action = self.core.drive_tick(now)
                led = self.core.take_led_change()
            if action is not None:
                if action.kind == "cmd" and self._token is not None:
                    m = WheelCommand()
                    m.left, m.right = float(action.left), float(action.right)
                    m.expiry_ms, m.claim_token = int(action.expiry_ms), self._token
                    self._wheel_pub.publish(m)
                elif action.kind == "stop":
                    self._send_stop()
            if not connected and self._token is not None:
                self._release()
            if led is not None:
                m = Leds()
                m.mask, m.values = led
                self._led_pub.publish(m)

        def _send_stop(self) -> None:
            if self._token is not None:
                m = WheelCommand()
                m.left = m.right = 0.0
                m.expiry_ms, m.claim_token = 1, self._token
                self._wheel_pub.publish(m)
            # Only stop what we hold: after a lost claim /romi/stop could hit
            # the new driver, and the lapsed lease already stopped the robot.
            if self._token is not None and self._stop_cli.service_is_ready():
                self._stop_cli.call_async(Trigger.Request())

        def shutdown(self) -> None:
            self._send_stop()
            self._release()
            self._server.stop()

    if not rclpy.ok():
        rclpy.init(args=args)
    return BridgeNode(cli_args=args)


def main(args=None):
    import rclpy
    node = create_node(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
