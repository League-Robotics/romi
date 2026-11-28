"""The ``romi_base`` ROS 2 node: a thin rclpy layer over ``romi_planner`` and
``romi_link`` (spec 6, 10). Everything that is not ROS lives in the pure
packages and in ``claim.py`` / ``convert.py``.

Threading. The link client calls back on its own I/O thread. Those callbacks
only put events on ``self._inbox``; a 100 Hz ROS timer drains it inside the
executor, so the planner, the claim state and the publishers are only touched
from executor threads, serialised by ``self._lock``. Action ``execute``
callbacks block (waiting for their request to finish), so run the node in a
``MultiThreadedExecutor`` with enough threads (``main`` uses 16).

Goal bookkeeping. The planner finishes requests strictly in the order it
accepted them (aborted ones first), one per ``update``; ``self._records`` is
kept in the same order, so each ``PlannerOutput.finished`` resolves the oldest
record. Jog requests (cmd_vel, drive, wheel_cmd) have records without a goal.
"""
from __future__ import annotations

import math
import queue
import threading
import time
import traceback
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, Optional

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import String, UInt8MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from romi_interfaces.action import GoTo, Move
from romi_interfaces.msg import (
    Bump, DriveCommand, Encoders, Leds, RomiStatus, WheelCommand,
)
from romi_interfaces.srv import Claim, Release, SetPose

from romi_link.api import LinkClient, LinkConfig
from romi_link.telemetry import FastFlag, FastTelemetry, LinkState, LinkStatus, SegDone, SlowTelemetry, Status
from romi_planner.api import (
    EStop, GoToR, GoToW, LimitError, Limits, MoveV, MoveX, Planner, Reason,
    Stop, WheelsV, WheelsX,
)
from romi_proto.messages import Estop as WireEstop, Jog, Seg, Stop as WireStop

from romi_base import convert
from romi_base.claim import ClaimManager

BASE_NAMES = ("left_wheel_joint", "right_wheel_joint")
LINK_CALL_TIMEOUT_S = 1.5


class Rejected(Exception):
    """A request was refused before anything was sent."""


@dataclass
class _Rec:
    """One planner request, in planner order."""
    kind: str                               # "jog" | "move" | "goto"
    goal_handle: Any = None
    done: threading.Event = field(default_factory=threading.Event)
    reason: Reason = Reason.ABORTED
    message: str = ""
    start_pose: Optional[tuple] = None      # (x_m, y_m, yaw) when it became head
    final_pose: Optional[tuple] = None
    goto_target: Optional[tuple] = None     # (frame, x, y) of a go_to goal
    cancel_sent: bool = False


class RomiBaseNode(Node):
    def __init__(self, link_factory: Optional[Callable[[LinkConfig], LinkClient]] = None,
                 planner_factory: Optional[Callable[[Limits], Planner]] = None,
                 clock: Callable[[], float] = time.monotonic,
                 node_name: str = "romi_base") -> None:
        super().__init__(node_name)
        self._mono = clock
        self._lock = threading.RLock()
        self._inbox: "queue.SimpleQueue[tuple]" = queue.SimpleQueue()
        self._declare_params()
        p = self.get_parameter
        self._track_m = p("track_width_m").value
        self._wheel_d = p("wheel_diameter_m").value
        self._cpr = p("counts_per_rev").value
        self._odom_frame = p("odom_frame").value
        self._base_frame = p("base_frame").value

        self._limits = Limits(
            track_width_mm=self._track_m * 1000.0,
            max_wheel_speed_mm_s=p("max_wheel_speed").value * 1000.0,
            max_v_mm_s=p("max_v").value * 1000.0,
            max_omega_rad_s=p("max_omega").value,
            max_accel_mm_s2=p("max_accel").value * 1000.0,
            max_alpha_rad_s2=p("max_alpha").value,
            queue_depth=int(p("queue_depth").value))
        self._planner_factory = planner_factory or self._default_planner_factory()
        self._planner: Planner = self._planner_factory(self._limits)

        self._claim = ClaimManager(clock, p("claim_lease_default_s").value,
                                   p("claim_lease_max_s").value)
        self._records: Deque[_Rec] = deque()
        self._goal_recs: Dict[int, _Rec] = {}
        self._last_fast: Optional[FastTelemetry] = None
        self._last_status_key: Optional[tuple] = None
        self._bump = convert.BumpTracker()
        self._play_warned = False
        self.last_rejection = ""          # most recent topic-command refusal (for tests/logs)
        self._link_state = LinkState.NO_ROBOT
        self._link_status = LinkStatus(LinkState.NO_ROBOT)

        self._make_interfaces()

        cfg = self._link_config()
        factory = link_factory or self._default_link_factory()
        self._link: LinkClient = factory(cfg)
        self._link.on_fast = lambda t: self._inbox.put(("fast", t))
        self._link.on_slow = lambda s: self._inbox.put(("slow", s))
        self._link.on_seg_done = lambda d: self._inbox.put(("segdone", d))
        self._link.on_status = lambda st: self._inbox.put(("status", st))
        self._link_state = self._link.status.state
        self._link_status = self._link.status

        self._timer = self.create_timer(0.01, self._tick, callback_group=self._cbg)
        self._status_timer = self.create_timer(0.5, self._publish_status,
                                               callback_group=self._cbg)
        self._link.start()
        self.get_logger().info(
            f"romi_base started (link mode {cfg.mode}); waiting for the robot")

    # --- construction helpers ------------------------------------------------

    @staticmethod
    def _default_planner_factory() -> Callable[[Limits], Planner]:
        from romi_planner.planner import create_planner
        return create_planner

    @staticmethod
    def _default_link_factory() -> Callable[[LinkConfig], LinkClient]:
        from romi_link.client import create_link_client
        return create_link_client

    def _declare_params(self) -> None:
        d = self.declare_parameter
        d("link_mode", "auto")                    # usb | uart | auto
        d("usb_port", "/dev/ttyACM0")
        d("uart_port", "/dev/ttyAMA0")
        d("usb_baud", 115200)
        d("uart_baud", 250000)
        d("tlm_period_ms", 20)
        d("dead_link_ms", 1000)                    # no telemetry for this long = link lost
        d("timeout_margin_pct", 50)                # SEG timeout = advisory x (100+margin)/100
        d("track_width_m", 0.141)
        d("wheel_diameter_m", 0.070)
        d("counts_per_rev", 1440.0)
        d("max_wheel_speed", 0.5)                 # m/s (placeholder until measured, spec 3.8)
        d("max_v", 0.4)                           # m/s body forward
        d("max_omega", 4.0)                       # rad/s
        d("max_accel", 1.0)                       # m/s^2 (also CONFIG wheel_accel)
        d("max_alpha", 10.0)                      # rad/s^2
        d("queue_depth", 4)                        # 32U4 segment queue incl. the one in progress
        d("default_cruise", 0.2)                  # m/s, peak wheel speed when a goal says 0
        d("default_goto_speed", 0.2)              # m/s
        d("default_arrive", 0.02)                 # m
        d("claim_lease_default_s", 5.0)
        d("claim_lease_max_s", 60.0)
        d("cmd_vel_expiry_ms", 250)               # short jog lifetime for cmd_vel streams
        d("max_jog_expiry_ms", 2000)              # clamp for drive / wheel_cmd expiry_ms
        d("odom_frame", "romi/odom")
        d("base_frame", "romi/base_link")
        d("publish_tf", True)

    def _link_config(self) -> LinkConfig:
        p = self.get_parameter
        return LinkConfig(
            mode=p("link_mode").value,
            usb_port=p("usb_port").value, uart_port=p("uart_port").value,
            usb_baud=int(p("usb_baud").value), uart_baud=int(p("uart_baud").value),
            wheel_accel=int(round(p("max_accel").value * 1000.0)),
            track_width=int(round(self._track_m * 1e6)),
            count_len=convert.count_len_nm(self._wheel_d, self._cpr),
            tlm_period=int(p("tlm_period_ms").value),
            timeout_margin=int(p("timeout_margin_pct").value),
            dead_link_periods=self._dead_link_periods())

    def _dead_link_periods(self) -> int:
        """romi_link's default (10 telemetry periods = 200 ms) declares the link
        lost, aborts motion and rediscovers on any scheduling hiccup of a loaded
        machine (seen against the simulated robot); wait ``dead_link_ms`` instead."""
        p = self.get_parameter
        period = max(1, int(p("tlm_period_ms").value))
        return max(1, math.ceil(int(p("dead_link_ms").value) / period))

    def _make_interfaces(self) -> None:
        self._cbg = ReentrantCallbackGroup()
        cb = dict(callback_group=self._cbg)
        sensor = qos_profile_sensor_data
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_odom = self.create_publisher(Odometry, "/romi/odom", sensor)
        self._pub_imu = self.create_publisher(Imu, "/romi/imu", sensor)
        self._pub_joint = self.create_publisher(JointState, "/romi/joint_states", sensor)
        self._pub_enc = self.create_publisher(Encoders, "/romi/encoders", sensor)
        self._pub_batt = self.create_publisher(BatteryState, "/romi/battery", sensor)
        self._pub_buttons = self.create_publisher(UInt8MultiArray, "/romi/buttons", sensor)
        self._pub_bump = self.create_publisher(Bump, "/romi/bump", 10)
        self._pub_status = self.create_publisher(RomiStatus, "/romi/status", latched)
        self._tf = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None

        self.create_subscription(Twist, "/romi/cmd_vel", self._on_cmd_vel, 10, **cb)
        self.create_subscription(DriveCommand, "/romi/drive", self._on_drive, 10, **cb)
        self.create_subscription(WheelCommand, "/romi/wheel_cmd", self._on_wheel_cmd, 10, **cb)
        self.create_subscription(Leds, "/romi/leds", self._on_leds, 10, **cb)
        self.create_subscription(String, "/romi/play", self._on_play, 10, **cb)

        self.create_service(Claim, "/romi/claim", self._srv_claim, **cb)
        self.create_service(Release, "/romi/release", self._srv_release, **cb)
        self.create_service(Trigger, "/romi/stop", self._srv_stop, **cb)
        self.create_service(Trigger, "/romi/estop", self._srv_estop, **cb)
        self.create_service(Trigger, "/romi/estop_clear", self._srv_estop_clear, **cb)
        self.create_service(SetPose, "/romi/set_pose", self._srv_set_pose, **cb)

        self._move_server = ActionServer(
            self, Move, "/romi/move", self._execute, goal_callback=self._goal_move,
            cancel_callback=self._cancel_cb, callback_group=self._cbg)
        self._goto_server = ActionServer(
            self, GoTo, "/romi/go_to", self._execute, goal_callback=self._goal_goto,
            cancel_callback=self._cancel_cb, callback_group=self._cbg)

    # --- lifecycle -------------------------------------------------------------

    def shutdown(self) -> None:
        """Stop the link and release every blocked goal (call before destroy_node)."""
        with self._lock:
            while self._records:
                self._finish_rec(self._records.popleft(), Reason.ABORTED, "node shutting down")
            for rec in self._goal_recs.values():
                rec.done.set()
        try:
            self._link.stop()
        except Exception as exc:  # pragma: no cover
            self.get_logger().warning(f"link stop failed: {exc}")

    # --- event pump (executor thread) --------------------------------------------

    def _tick(self) -> None:
        with self._lock:
            while True:
                try:
                    item = self._inbox.get_nowait()
                except queue.Empty:
                    break
                try:
                    self._handle(item)
                except Exception:
                    self.get_logger().error(f"error handling {item[0]}:\n{traceback.format_exc()}")
            if self._claim.poll():
                self.get_logger().warning("claim lease lapsed; stopping the robot")
                self._stop_requested()
                self._publish_status()

    def _handle(self, item: tuple) -> None:
        kind = item[0]
        if kind == "fast":
            self._on_fast(item[1])
        elif kind == "slow":
            self._on_slow(item[1])
        elif kind == "segdone":
            self._planner.on_seg_done(item[1])
        elif kind == "status":
            self._on_link_status(item[1])
        elif kind == "ack":
            self._on_ack(item[1], item[2])

    # --- link status ---------------------------------------------------------------

    def _on_link_status(self, st: LinkStatus) -> None:
        was = self._link_state
        self._link_status = st
        self._link_state = st.state
        if was == LinkState.CONNECTED and st.state != LinkState.CONNECTED:
            self.get_logger().warning(f"link lost ({st.detail}); aborting active motion")
            self._reset_planner(Reason.ABORTED, "link lost")
        self._publish_status()

    def _reset_planner(self, reason: Reason, message: str) -> None:
        self._planner = self._planner_factory(self._limits)
        while self._records:
            self._finish_rec(self._records.popleft(), reason, message)

    # --- telemetry -------------------------------------------------------------------

    def _stamp(self):
        return self.get_clock().now().to_msg()

    def _stamp_at(self, rx_time: float):
        """Time of reception of a frame, not of its (timer-driven) processing: the
        100 Hz drain bunches frames when the machine is loaded, and stamps taken
        at processing time then make the IMU rate and the wheel speeds look
        irregular to anyone integrating them. ``rx_time`` is the link's monotonic
        clock; an implausible lag (clock mismatch) falls back to now."""
        lag = self._mono() - rx_time
        if not 0.0 <= lag <= 1.0:
            lag = 0.0
        return (self.get_clock().now() - Duration(seconds=lag)).to_msg()

    def _on_fast(self, t: FastTelemetry) -> None:
        self._last_fast = t
        stamp = self._stamp_at(t.rx_time)
        od = convert.odom_values(t, self._track_m)
        q = convert.quaternion_from_yaw(od.yaw)

        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = self._odom_frame
        m.child_frame_id = self._base_frame
        m.pose.pose.position.x, m.pose.pose.position.y = od.x, od.y
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
         m.pose.pose.orientation.z, m.pose.pose.orientation.w) = q
        m.twist.twist.linear.x = od.vx
        m.twist.twist.angular.z = od.wz
        self._pub_odom.publish(m)

        if self._tf is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x, tf.transform.translation.y = od.x, od.y
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = q
            self._tf.sendTransform(tf)

        gyro, accel = convert.imu_values(t)
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self._base_frame
        imu.orientation_covariance[0] = -1.0       # no orientation estimate
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = gyro
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = accel
        self._pub_imu.publish(imu)

        jv = convert.joint_values(t, self._wheel_d, self._cpr)
        js = JointState()
        js.header.stamp = stamp
        js.name = list(BASE_NAMES)
        js.position = list(jv.positions)
        js.velocity = list(jv.velocities)
        self._pub_joint.publish(js)

        ev = convert.encoder_values(t)
        e = Encoders()
        e.header.stamp = stamp
        e.header.frame_id = self._base_frame
        e.left_count, e.right_count = ev.left_count, ev.right_count
        e.left_velocity, e.right_velocity = ev.left_velocity, ev.right_velocity
        e.left_reference, e.right_reference = ev.left_reference, ev.right_reference
        self._pub_enc.publish(e)

        if self._link_state == LinkState.CONNECTED:
            self._run_planner(t)

    def _on_slow(self, s: SlowTelemetry) -> None:
        stamp = self._stamp_at(s.rx_time)
        b = BatteryState()
        b.header.stamp = stamp
        b.voltage = convert.battery_volts(s)
        nan = float("nan")
        b.current = b.charge = b.capacity = b.design_capacity = nan
        b.percentage = nan
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        b.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        b.present = True
        self._pub_batt.publish(b)

        btn = UInt8MultiArray()
        btn.data = convert.buttons_list(s)
        self._pub_buttons.publish(btn)

        for ev in self._bump.update(s):
            m = Bump()
            m.header.stamp = stamp
            m.header.frame_id = self._base_frame
            m.kind, m.count, m.peak = ev.kind, ev.count, ev.peak
            self._pub_bump.publish(m)

    def _publish_status(self) -> None:
        with self._lock:
            st = self._link_status
            t = self._last_fast
            m = RomiStatus()
            m.header.stamp = self._stamp()
            m.link = int(st.state)
            m.port = st.port
            m.device_name = st.device.name if st.device else ""
            m.device_uid = st.device.serial if st.device else ""
            m.estop = bool(t and convert.estop_latched(t))
            m.claimed = self._claim.held
            m.claim_owner = self._claim.owner
            m.flags = int(t.flags) if t else 0
            m.lost_frames = st.lost_frames
            key = (m.link, m.port, m.device_name, m.device_uid, m.estop, m.claimed,
                   m.claim_owner, m.flags, m.lost_frames)
            # The 2 Hz timer is the heartbeat; changes call this directly.
            self._pub_status.publish(m)
            self._last_status_key = key

    # --- planner pump ----------------------------------------------------------------

    def _run_planner(self, t: FastTelemetry) -> None:
        was_estop = self._last_status_key is not None and self._last_status_key[4]
        out = self._planner.update(t, t.rx_time)
        for cmd in out.commands:
            self._send(cmd)
        if out.finished is not None and self._records:
            rec = self._records.popleft()
            self._finish_rec(rec, out.finished, out.message)
            if self._records:
                self._records[0].start_pose = self._pose()
        if convert.estop_latched(t) != was_estop:
            self._publish_status()

    def _send(self, cmd) -> None:
        link = self._link
        if isinstance(cmd, Jog):
            link.send_jog(cmd)
            return
        if isinstance(cmd, Seg):
            fut = link.send_seg(cmd)
        elif isinstance(cmd, WireStop):
            fut = link.send_stop()
        elif isinstance(cmd, WireEstop):
            fut = link.send_estop()
        else:  # pragma: no cover
            self.get_logger().warning(f"planner emitted unexpected {cmd!r}")
            return
        fut.add_done_callback(lambda f, c=cmd: self._inbox.put(("ack", c, f)))

    def _on_ack(self, cmd, fut) -> None:
        try:
            ack = fut.result()
        except Exception as exc:
            self.get_logger().warning(f"{type(cmd).__name__} not acknowledged: {exc}")
            return
        if ack.status == Status.OK:
            if isinstance(cmd, Seg):
                self._planner.on_acked(cmd)
            return
        self.get_logger().warning(
            f"{type(cmd).__name__} rejected by the robot: status {int(ack.status)}")
        if isinstance(cmd, Seg):
            self._planner.on_rejected(cmd, ack.status)

    def _pose(self) -> tuple:
        t = self._last_fast
        if t is None:
            return (0.0, 0.0, 0.0)
        return (t.x / 10000.0, t.y / 10000.0, convert.yaw_rad(t))

    def _finish_rec(self, rec: _Rec, reason: Reason, message: str) -> None:
        rec.reason = reason
        rec.message = message
        rec.final_pose = self._pose()
        rec.done.set()

    # --- submission ----------------------------------------------------------------

    def _submit(self, request, rec: _Rec) -> _Rec:
        """Hand a request to the planner and record it. Raises ``Rejected``."""
        with self._lock:
            if self._link_state != LinkState.CONNECTED:
                raise Rejected(f"robot not connected (link state {int(self._link_state)})")
            t = self._last_fast
            if t is None or t.flags & FastFlag.GYRO_CALIBRATING:
                raise Rejected("robot not ready: gyro bias calibrating after connect")
            try:
                self._planner.submit(request)
            except LimitError as exc:
                raise Rejected(f"limit exceeded: {exc}") from exc
            if not self._records:
                rec.start_pose = self._pose()
            elif rec.start_pose is None:
                rec.start_pose = self._pose()
            self._records.append(rec)
            return rec

    def _stop_requested(self, estop: bool = False) -> None:
        with self._lock:
            self._planner.submit(EStop() if estop else Stop())

    # --- topic commands ------------------------------------------------------------

    def _reject_topic(self, what: str, why: str) -> None:
        self.last_rejection = f"{what}: {why}"
        self.get_logger().warning(f"{what} refused: {why}", throttle_duration_sec=2.0)

    def _jog(self, what: str, request) -> None:
        try:
            self._submit(request, _Rec("jog"))
        except Rejected as exc:
            self._reject_topic(what, str(exc))

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            ok, why = self._claim.allow_unclaimed()
            if not ok:
                return self._reject_topic("cmd_vel", why)
            self._jog("cmd_vel", MoveV(
                v_x_mm_s=convert.m_to_mm(msg.linear.x), omega_rad_s=msg.angular.z,
                duration_ms=int(self.get_parameter("cmd_vel_expiry_ms").value)))

    def _expiry(self, ms: int) -> int:
        return min(int(ms), int(self.get_parameter("max_jog_expiry_ms").value))

    def _on_drive(self, msg: DriveCommand) -> None:
        with self._lock:
            ok, why = self._claim.check(msg.claim_token)
            if not ok:
                return self._reject_topic("drive", why)
            if msg.expiry_ms == 0:
                return self._reject_topic("drive", "expiry_ms must be > 0")
            self._jog("drive", MoveV(
                v_x_mm_s=convert.m_to_mm(msg.vx), omega_rad_s=msg.omega,
                duration_ms=self._expiry(msg.expiry_ms)))

    def _on_wheel_cmd(self, msg: WheelCommand) -> None:
        with self._lock:
            ok, why = self._claim.check(msg.claim_token)
            if not ok:
                return self._reject_topic("wheel_cmd", why)
            if msg.expiry_ms == 0:
                return self._reject_topic("wheel_cmd", "expiry_ms must be > 0")
            self._jog("wheel_cmd", WheelsV(
                left_mm_s=convert.m_to_mm(msg.left), right_mm_s=convert.m_to_mm(msg.right),
                duration_ms=self._expiry(msg.expiry_ms)))

    def _on_leds(self, msg: Leds) -> None:
        if self._link_state != LinkState.CONNECTED:
            return
        self._link.set_leds(msg.mask & 0x07, msg.values & 0x07)

    def _on_play(self, msg: String) -> None:
        # The link protocol (spec 14) has no buzzer command: unsupported.
        if not self._play_warned:
            self._play_warned = True
            self.get_logger().warning("/romi/play is not supported by the serial link; ignored")

    # --- services -----------------------------------------------------------------

    def _srv_claim(self, req: Claim.Request, resp: Claim.Response) -> Claim.Response:
        with self._lock:
            r = self._claim.claim(req.owner, float(req.lease_s), req.token)
            resp.granted = r.granted
            resp.token = r.token
            resp.holder = r.holder
            resp.message = r.message
            if r.expires_at:
                exp = self.get_clock().now() + Duration(
                    seconds=max(0.0, r.expires_at - self._mono()))
                resp.lease_expires = exp.to_msg()
            if r.granted and r.message != "renewed":
                self.get_logger().info(f"claim granted to {r.holder!r}")
            elif not r.granted:
                self.get_logger().warning(f"claim refused: {r.message}")
            self._publish_status()
        return resp

    def _srv_release(self, req: Release.Request, resp: Release.Response) -> Release.Response:
        with self._lock:
            ok, msg = self._claim.release(req.token)
            resp.success, resp.message = ok, msg
            if ok:
                self._stop_requested()
                self._publish_status()
        return resp

    def _trigger(self, resp: Trigger.Response, estop: bool) -> Trigger.Response:
        name = "estop" if estop else "stop"
        with self._lock:
            if self._link_state != LinkState.CONNECTED:
                resp.success = False
                resp.message = "robot not connected"
                return resp
            self._stop_requested(estop)
        resp.success = True
        resp.message = f"{name} requested"
        return resp

    def _srv_stop(self, req, resp):
        return self._trigger(resp, False)

    def _srv_estop(self, req, resp):
        return self._trigger(resp, True)

    def _srv_estop_clear(self, req, resp):
        if self._link_state != LinkState.CONNECTED:
            resp.success, resp.message = False, "robot not connected"
            return resp
        return self._wait_ack(self._link.send_estop_clear(), resp, "estop cleared")

    def _srv_set_pose(self, req: SetPose.Request, resp: SetPose.Response) -> SetPose.Response:
        if self._link_state != LinkState.CONNECTED:
            resp.success, resp.message = False, "robot not connected"
            return resp
        x, y, yaw = convert.pose_to_wire(req.x, req.y, req.yaw)
        return self._wait_ack(self._link.set_pose(x, y, yaw), resp, "pose set")

    def _wait_ack(self, fut, resp, ok_message: str):
        try:
            ack = fut.result(timeout=LINK_CALL_TIMEOUT_S)
        except Exception as exc:
            resp.success, resp.message = False, f"link error: {exc!r}"
            return resp
        if ack.status == Status.OK:
            resp.success, resp.message = True, ok_message
        else:
            resp.success, resp.message = False, f"robot refused (status {int(ack.status)})"
        return resp

    # --- actions -------------------------------------------------------------------

    def _goal_move(self, goal: Move.Goal) -> GoalResponse:
        return self._accept_goal(goal, "move", self._build_move)

    def _goal_goto(self, goal: GoTo.Goal) -> GoalResponse:
        return self._accept_goal(goal, "goto", self._build_goto)

    def _accept_goal(self, goal, kind: str, build) -> GoalResponse:
        """Called in arrival order. The goal is always accepted so that a
        refusal can be reported as a result (reason REJECTED plus a message)."""
        rec = _Rec(kind)
        with self._lock:
            try:
                ok, why = self._claim.check(goal.claim_token)
                if not ok:
                    raise Rejected(why)
                req = build(goal, rec)
                self._submit(req, rec)
            except Rejected as exc:
                rec.reason, rec.message = Reason.REJECTED, str(exc)
                rec.done.set()
                self.get_logger().warning(f"{kind} goal rejected: {exc}")
            self._goal_recs[id(goal)] = rec
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _cruise(self, v: float) -> float:
        return convert.m_to_mm(v if v > 0 else self.get_parameter("default_cruise").value)

    def _build_move(self, g: Move.Goal, rec: _Rec):
        cruise = self._cruise(g.cruise)
        if g.mode == Move.Goal.MODE_BODY:
            path = abs(convert.m_to_mm(g.distance)) + abs(g.rotation) * self._limits.track_width_mm / 2
            req_cls = lambda to: MoveX(convert.m_to_mm(g.distance), g.rotation, cruise, to, g.replace)
        elif g.mode == Move.Goal.MODE_WHEELS:
            path = max(abs(convert.m_to_mm(g.left_distance)), abs(convert.m_to_mm(g.right_distance)))
            req_cls = lambda to: WheelsX(convert.m_to_mm(g.left_distance),
                                         convert.m_to_mm(g.right_distance), cruise, to, g.replace)
        else:
            raise Rejected(f"unknown move mode {g.mode}")
        return req_cls(self._timeout_ms(g.timeout, path / cruise))

    def _build_goto(self, g: GoTo.Goal, rec: _Rec):
        speed = convert.m_to_mm(g.speed if g.speed > 0 else
                                self.get_parameter("default_goto_speed").value)
        arrive = convert.m_to_mm(g.arrive if g.arrive > 0 else
                                 self.get_parameter("default_arrive").value)
        x, y = convert.m_to_mm(g.x), convert.m_to_mm(g.y)
        if g.frame == GoTo.Goal.FRAME_ROBOT:
            dist = math.hypot(x, y)
            cls = GoToR
        elif g.frame == GoTo.Goal.FRAME_WORLD:
            px, py, _ = self._pose()
            dist = math.hypot(x - px * 1000.0, y - py * 1000.0)
            cls = GoToW
        else:
            raise Rejected(f"unknown frame {g.frame}")
        rec.goto_target = (g.frame, g.x, g.y)
        return cls(x, y, speed, arrive, self._timeout_ms(g.timeout, dist / speed + 3.0),
                   g.replace)

    @staticmethod
    def _timeout_ms(timeout_s: float, nominal_s: float) -> int:
        """Goal timeout; 0 = derive from the profile (twice nominal plus slack)."""
        if timeout_s > 0:
            return max(1, int(timeout_s * 1000))
        return int((2.0 * nominal_s + 2.0) * 1000)

    def _progress(self, rec: _Rec) -> tuple:
        """(distance, rotation) done since the record became head, from odometry."""
        sx, sy, syaw = rec.start_pose or self._pose()
        x, y, yaw = rec.final_pose if rec.final_pose else self._pose()
        d = (x - sx) * math.cos(syaw) + (y - sy) * math.sin(syaw)
        return d, yaw - syaw

    def _goto_feedback(self, rec: _Rec) -> tuple:
        frame, gx, gy = rec.goto_target
        sx, sy, syaw = rec.start_pose or self._pose()
        if frame == GoTo.Goal.FRAME_ROBOT:
            tx = sx + gx * math.cos(syaw) - gy * math.sin(syaw)
            ty = sy + gx * math.sin(syaw) + gy * math.cos(syaw)
        else:
            tx, ty = gx, gy
        x, y, yaw = self._pose()
        err = math.atan2(ty - y, tx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        return math.hypot(tx - x, ty - y), err

    def _execute(self, goal_handle):
        is_move = isinstance(goal_handle.request, Move.Goal)
        with self._lock:
            rec = self._goal_recs.pop(id(goal_handle.request), None)
        if rec is None:  # pragma: no cover - identity of request objects not preserved
            rec = _Rec("move" if is_move else "goto")
            rec.reason, rec.message = Reason.REJECTED, "internal: goal not registered"
            rec.done.set()
        rec.goal_handle = goal_handle
        while not rec.done.wait(0.1):
            if not rclpy.ok():
                break
            if goal_handle.is_cancel_requested and not rec.cancel_sent:
                rec.cancel_sent = True
                with self._lock:
                    self._stop_requested()
            with self._lock:
                fb = (Move if is_move else GoTo).Feedback()
                if is_move:
                    fb.distance, fb.rotation = self._progress(rec)
                    fb.queue = min(255, self._last_fast.queue if self._last_fast else 0)
                elif rec.goto_target:
                    fb.distance_remaining, fb.heading_error = self._goto_feedback(rec)
            try:
                goal_handle.publish_feedback(fb)
            except Exception:
                self.get_logger().error(traceback.format_exc())

        result = (Move if is_move else GoTo).Result()
        result.reason = int(rec.reason.code)
        result.message = rec.message
        with self._lock:
            if is_move:
                result.distance, result.rotation = self._progress(rec)
            else:
                result.x, result.y, result.yaw = rec.final_pose or self._pose()
        if rec.reason == Reason.DONE:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RomiBaseNode()
    executor = MultiThreadedExecutor(num_threads=16)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
