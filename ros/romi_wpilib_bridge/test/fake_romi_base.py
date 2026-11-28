"""A fake ``romi_base`` for testing the WPILib bridge: it publishes state,
implements claim/release/stop, simulates the wheels (a wheel_cmd is a jog that
expires) and records everything the bridge does to it.

Used in-process by test_node.py and as a program by the container proof
(``test/container/proof.sh``):

    python3 fake_romi_base.py EVENTS.jsonl [--hold-claim other] [--ctl DIR]

Every recorded event is one JSON line ``{"t": seconds, "ev": name, ...}``.
With ``--hold-claim NAME`` the robot starts claimed by NAME (a refusal for the
bridge) until the file ``DIR/release_other`` appears.
"""
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from romi_interfaces.msg import Encoders, Leds, RomiStatus, WheelCommand
from romi_interfaces.srv import Claim, Release
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import UInt8MultiArray
from std_srvs.srv import Trigger

M_PER_COUNT = 1.0 / 6545.0  # Romi: 1440 counts per 70 mm wheel turn
TOKEN = "fake-token"


class FakeRomiBase(Node):
    def __init__(self, events_path=None, hold_claim=None, ctl_dir=None, lease_max=10.0):
        super().__init__("fake_romi_base")
        self.events = []
        self._fh = open(events_path, "a", buffering=1) if events_path else None
        self.t0 = time.monotonic()
        self.holder = hold_claim            # owner string of the lease holder or None
        self.token = "other-token" if hold_claim else None
        self.lease_until = (time.monotonic() + 1e9) if hold_claim else 0.0
        self.lease_max = lease_max
        self.ctl_dir = ctl_dir
        self.estop = False
        self.left_count = 0.0
        self.right_count = 0.0
        self.vl = self.vr = 0.0
        self.cmd_until = 0.0
        self.gyro_z = 0.0
        self.accel = (0.0, 0.0, 9.80665)
        self.buttons = [0, 0, 0]
        self.joy = None
        self._marks = set()

        self.create_service(Claim, "/romi/claim", self._claim)
        self.create_service(Release, "/romi/release", self._release)
        self.create_service(Trigger, "/romi/stop", self._stop)
        self.create_subscription(WheelCommand, "/romi/wheel_cmd", self._wheel_cmd, 10)
        self.create_subscription(Leds, "/romi/leds", lambda m: self.rec("leds", mask=m.mask, values=m.values), 10)
        self._enc_pub = self.create_publisher(Encoders, "/romi/encoders", qos_profile_sensor_data)
        self._imu_pub = self.create_publisher(Imu, "/romi/imu", qos_profile_sensor_data)
        self._btn_pub = self.create_publisher(UInt8MultiArray, "/romi/buttons", qos_profile_sensor_data)
        self.joy_pub = self.create_publisher(Joy, "/romi/joy", qos_profile_sensor_data)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(RomiStatus, "/romi/status", latched)
        self._last = time.monotonic()
        self.create_timer(0.02, self._tick)
        self.publish_status()

    # -- recording --------------------------------------------------------------
    def rec(self, ev, **kw):
        e = {"t": round(time.monotonic() - self.t0, 3), "ev": ev}
        e.update(kw)
        self.events.append(e)
        if self._fh:
            self._fh.write(json.dumps(e) + "\n")

    def of(self, ev):
        return [e for e in self.events if e["ev"] == ev]

    # -- services ---------------------------------------------------------------
    def _claim(self, req, res):
        now = time.monotonic()
        if self.holder is not None and now > self.lease_until:
            self.holder = self.token = None
            self.rec("lease_lapsed")
        if self.holder is None and not req.token:
            self.holder, self.token = req.owner, TOKEN
        elif req.token != self.token:
            res.granted, res.holder, res.message = False, self.holder or "", "held"
            self.rec("claim", owner=req.owner, granted=False, holder=self.holder)
            return res
        self.lease_until = now + min(req.lease_s, self.lease_max)
        res.granted, res.token, res.holder = True, self.token, self.holder
        self.rec("claim", owner=req.owner, granted=True, renew=bool(req.token))
        self.publish_status()
        return res

    def _release(self, req, res):
        ok = req.token == self.token and self.token is not None
        if ok:
            self.holder = self.token = None
            self.vl = self.vr = 0.0
        self.rec("release", ok=ok)
        res.success = ok
        self.publish_status()
        return res

    def _stop(self, req, res):
        self.vl = self.vr = 0.0
        self.cmd_until = 0.0
        self.rec("stop")
        res.success = True
        return res

    def _wheel_cmd(self, m):
        ok = self.token is not None and m.claim_token == self.token and time.monotonic() < self.lease_until
        self.rec("wheel_cmd", left=round(m.left, 4), right=round(m.right, 4),
                 expiry_ms=m.expiry_ms, accepted=ok)
        if ok:
            self.vl, self.vr = m.left, m.right
            self.cmd_until = time.monotonic() + m.expiry_ms / 1000.0

    # -- state ------------------------------------------------------------------
    def publish_status(self):
        m = RomiStatus()
        m.link = RomiStatus.LINK_CONNECTED
        m.device_name = "fake"
        m.estop = self.estop
        m.claimed = self.holder is not None
        m.claim_owner = self.holder or ""
        self._status_pub.publish(m)

    def _scan_marks(self):
        # proof.sh drops files mark_<name> into the ctl dir between phases; they
        # are recorded with this node's clock so phases and events share one
        # ordering (appending from the host to the same file is not reliable
        # across a bind mount).
        if not self.ctl_dir:
            return
        for f in sorted(os.listdir(self.ctl_dir)):
            if f.startswith("mark_") and f not in self._marks:
                self._marks.add(f)
                self.rec("mark", name=f[5:])

    def _tick(self):
        now = time.monotonic()
        dt, self._last = now - self._last, now
        if (self.ctl_dir and self.token == "other-token"
                and os.path.exists(os.path.join(self.ctl_dir, "release_other"))):
            self.holder = self.token = None
            self.rec("other_released")
        self._scan_marks()
        if now > self.cmd_until:
            self.vl = self.vr = 0.0
        self.left_count += self.vl * dt / M_PER_COUNT
        self.right_count += self.vr * dt / M_PER_COUNT
        e = Encoders()
        e.left_count, e.right_count = int(self.left_count), int(self.right_count)
        e.left_velocity, e.right_velocity = float(self.vl), float(self.vr)
        self._enc_pub.publish(e)
        imu = Imu()
        imu.angular_velocity.z = float(self.gyro_z)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = self.accel
        self._imu_pub.publish(imu)
        b = UInt8MultiArray()
        b.data = list(self.buttons)
        self._btn_pub.publish(b)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    events = argv.pop(0) if argv and not argv[0].startswith("--") else None
    hold, ctl = None, None
    while argv:
        a = argv.pop(0)
        if a == "--hold-claim":
            hold = argv.pop(0)
        elif a == "--ctl":
            ctl = argv.pop(0)
    rclpy.init()
    node = FakeRomiBase(events, hold, ctl)
    node.rec("ready")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
