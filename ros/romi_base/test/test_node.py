"""Node tests: run in the ROS container against FakeLinkClient
(scripts/ros-container.sh colcon test --packages-select romi_base)."""
import os
import sys
import threading
import time

import pytest

# Isolate from other ROS graphs on the same network (other containers, other tests).
os.environ["ROS_DOMAIN_ID"] = str(90 + os.getpid() % 10)

sys.path.insert(0, os.path.dirname(__file__))

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import UInt8MultiArray
from std_srvs.srv import Trigger

from fake_link import FakeLinkClient
from romi_interfaces.action import GoTo, Move
from romi_interfaces.msg import (
    Bump, DriveCommand, Encoders, Leds, RomiStatus, WheelCommand,
)
from romi_interfaces.srv import Claim, Release, SetPose
from romi_link.telemetry import FastFlag, LinkState, SlowTelemetry
from romi_proto.messages import Estop, EstopClear, Jog, Seg, Stop
from romi_base.node import RomiBaseNode


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = cond()
        if v:
            return v
        time.sleep(0.01)
    raise AssertionError("timed out")


class Harness:
    def __init__(self, **link_kw):
        self.link = FakeLinkClient(**link_kw)
        self.node = RomiBaseNode(
            link_factory=lambda cfg: self._wire(cfg),
            node_name="romi_base_test")
        self.client = Node("romi_test_client")
        self.ex = MultiThreadedExecutor(num_threads=16)
        self.ex.add_node(self.node)
        self.ex.add_node(self.client)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()
        self._clients = {}
        self._acs = {}

    def _wire(self, cfg):
        self.link.config = cfg
        return self.link

    def connect(self, ready=True):
        self.link.flags = 0 if ready else int(FastFlag.GYRO_CALIBRATING)
        self.link.set_state(LinkState.CONNECTED)
        wait_for(lambda: self.node._last_fast is not None)

    def sub(self, typ, topic, qos=qos_profile_sensor_data):
        box = []
        self.client.create_subscription(typ, topic, box.append, qos)
        return box

    def call(self, typ, name, req, timeout=5.0):
        key = (typ, name)
        if key not in self._clients:
            self._clients[key] = self.client.create_client(typ, name)
        cli = self._clients[key]
        assert cli.wait_for_service(timeout)
        fut = cli.call_async(req)
        wait_for(fut.done, timeout)
        return fut.result()

    def action(self, typ, name, goal, timeout=10.0, send_only=False):
        if (typ, name) not in self._acs:
            self._acs[(typ, name)] = ActionClient(self.client, typ, name)
        ac = self._acs[(typ, name)]
        assert ac.wait_for_server(5.0)
        fb = []
        gf = ac.send_goal_async(goal, feedback_callback=fb.append)
        wait_for(gf.done)
        gh = gf.result()
        if send_only:
            return ac, gh, fb
        rf = gh.get_result_async()
        wait_for(rf.done, timeout)
        return rf.result(), fb

    def pub(self, typ, topic):
        return self.client.create_publisher(typ, topic, 10)

    def claim(self, owner="alice", lease=5.0, token=""):
        return self.call(Claim, "/romi/claim", Claim.Request(owner=owner, lease_s=float(lease), token=token))

    def close(self):
        self.node.shutdown()
        time.sleep(0.3)               # let blocked action threads return
        self.ex.shutdown()
        self.thread.join(5)
        self.node.destroy_node()
        self.client.destroy_node()


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def h():
    hh = Harness()
    hh.connect()
    yield hh
    hh.close()


# --- republish ----------------------------------------------------------------

def test_republish_fast_and_slow(h):
    odom = h.sub(Odometry, "/romi/odom")
    imu = h.sub(Imu, "/romi/imu")
    joints = h.sub(JointState, "/romi/joint_states")
    enc = h.sub(Encoders, "/romi/encoders")
    batt = h.sub(BatteryState, "/romi/battery")
    btn = h.sub(UInt8MultiArray, "/romi/buttons")
    bump = h.sub(Bump, "/romi/bump", 10)
    h.link.fast_kw = dict(x=5000, y=-2000, yaw=9000, vel_l=100, vel_r=100, enc_l=1440,
                          enc_r=1440, ref_l=110, ref_r=110, gyro=(0, 0, 1000),
                          accel=(0, 0, 16393))
    wait_for(lambda: odom and imu and joints and enc)
    o = odom[-1]
    assert o.header.frame_id == "romi/odom" and o.child_frame_id == "romi/base_link"
    assert o.pose.pose.position.x == pytest.approx(0.5)
    assert o.pose.pose.position.y == pytest.approx(-0.2)
    assert o.pose.pose.orientation.z == pytest.approx(0.7071, abs=1e-3)
    assert o.twist.twist.linear.x == pytest.approx(0.1)
    assert imu[-1].angular_velocity.z == pytest.approx(0.1527, abs=1e-3)
    assert imu[-1].linear_acceleration.z == pytest.approx(9.8, abs=0.05)
    assert joints[-1].position[0] == pytest.approx(6.2832, abs=1e-3)
    assert list(joints[-1].name) == ["left_wheel_joint", "right_wheel_joint"]
    assert enc[-1].left_count == 1440 and enc[-1].left_reference == pytest.approx(0.11)

    def slow(**kw):
        base = dict(rx_time=0.0, report_seq=0, battery_mv=7400, buttons=0b010, crc_errors=0,
                    rx_overruns=0, i2c_errors=0, loop_overruns=0, impact_count=0,
                    impact_peak=0, skid_count=0, skid_peak=0, uptime_s=1)
        base.update(kw)
        h.link.on_slow(SlowTelemetry(**base))

    slow()
    wait_for(lambda: batt and btn)
    assert batt[-1].voltage == pytest.approx(7.4)
    assert list(btn[-1].data) == [0, 1, 0]
    assert not bump
    slow(impact_count=1, impact_peak=900)
    slow(impact_count=1, impact_peak=900)        # same event again: no new message
    wait_for(lambda: bump)
    time.sleep(0.2)
    assert len(bump) == 1 and bump[0].kind == Bump.KIND_IMPACT and bump[0].peak == 900
    slow(impact_count=1, impact_peak=900, skid_count=2, skid_peak=70)
    wait_for(lambda: len(bump) == 2)
    assert bump[1].kind == Bump.KIND_SKID and bump[1].count == 2


def test_status_is_latched_and_reports_link_estop_claim(h):
    st = h.sub(RomiStatus, "/romi/status",
               QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL))
    wait_for(lambda: st)
    assert st[-1].link == RomiStatus.LINK_CONNECTED and st[-1].device_name == "romi-7"
    assert st[-1].device_uid == "0000002A" and st[-1].port == "usb"
    assert not st[-1].claimed
    h.claim("alice")
    wait_for(lambda: st[-1].claimed and st[-1].claim_owner == "alice")
    h.link.flags = int(FastFlag.ESTOP_LATCHED)
    wait_for(lambda: st[-1].estop and st[-1].flags & 1)


# --- claim --------------------------------------------------------------------

def test_claim_grant_renew_refuse_lapse_reclaim_release(h):
    r = h.claim("alice", 0.6)
    assert r.granted and r.token and r.holder == "alice"
    tok = r.token
    r2 = h.claim("alice", 0.6, tok)
    assert r2.granted and r2.token == tok
    r3 = h.claim("bob")
    assert not r3.granted and r3.holder == "alice"
    time.sleep(0.9)                                   # lease lapses
    r4 = h.claim("bob", 5.0)
    assert r4.granted and r4.token != tok
    rel = h.call(Release, "/romi/release", Release.Request(token="bad"))
    assert not rel.success
    rel = h.call(Release, "/romi/release", Release.Request(token=r4.token))
    assert rel.success
    assert h.claim("carol").granted


def test_lapse_stops_robot(h):
    h.claim("alice", 0.4)
    n = len(h.link.of_type(Stop))
    wait_for(lambda: len(h.link.of_type(Stop)) > n, 3.0)


# --- cmd_vel / drive / wheel_cmd -----------------------------------------------

def twist(x=0.1, w=0.0):
    t = Twist()
    t.linear.x = x
    t.angular.z = w
    return t


def test_cmd_vel_jog_only_while_unclaimed(h):
    p = h.pub(Twist, "/romi/cmd_vel")
    p.publish(twist(0.1, 0.0))
    jog = wait_for(lambda: h.link.of_type(Jog))[0]
    assert jog.vl == jog.vr == 100 and jog.time == 250
    h.link.sent.clear()
    tok = h.claim("alice").token
    time.sleep(0.2)
    h.link.sent.clear()
    p.publish(twist(0.1))
    time.sleep(0.4)
    assert not h.link.of_type(Jog)
    assert "claimed" in h.node.last_rejection


def test_drive_needs_token(h):
    p = h.pub(DriveCommand, "/romi/drive")
    tok = h.claim("alice").token
    p.publish(DriveCommand(vx=0.2, omega=0.0, expiry_ms=300, claim_token="wrong"))
    time.sleep(0.4)
    assert not h.link.of_type(Jog)
    assert "token" in h.node.last_rejection
    p.publish(DriveCommand(vx=0.2, omega=0.0, expiry_ms=300, claim_token=tok))
    jog = wait_for(lambda: h.link.of_type(Jog))[0]
    assert jog.vl == jog.vr == 200 and jog.time == 300


def test_wheel_cmd_m_per_s_and_limit(h):
    p = h.pub(WheelCommand, "/romi/wheel_cmd")
    tok = h.claim("bridge").token
    p.publish(WheelCommand(left=0.1, right=0.2, expiry_ms=300, claim_token=tok))
    jog = wait_for(lambda: h.link.of_type(Jog))[0]
    assert (jog.vl, jog.vr) == (100, 200)
    h.link.sent.clear()
    p.publish(WheelCommand(left=5.0, right=5.0, expiry_ms=300, claim_token=tok))   # > max
    time.sleep(0.4)
    assert not h.link.of_type(Jog) and "limit" in h.node.last_rejection


def test_leds_and_play(h):
    h.pub(Leds, "/romi/leds").publish(Leds(mask=0x05, values=0x01))
    wait_for(lambda: h.link.leds)
    assert h.link.leds[0] == (5, 1)


# --- services ---------------------------------------------------------------------

def test_stop_estop_clear_accepted_from_anyone_even_when_claimed(h):
    h.claim("alice")
    r = h.call(Trigger, "/romi/stop", Trigger.Request())
    assert r.success
    wait_for(lambda: h.link.of_type(Stop))
    r = h.call(Trigger, "/romi/estop", Trigger.Request())
    assert r.success
    wait_for(lambda: h.link.of_type(Estop))
    r = h.call(Trigger, "/romi/estop_clear", Trigger.Request())
    assert r.success and h.link.of_type(EstopClear)
    h.link.ack_status = 5
    r = h.call(Trigger, "/romi/estop_clear", Trigger.Request())
    assert not r.success


def test_set_pose(h):
    import math
    r = h.call(SetPose, "/romi/set_pose", SetPose.Request(x=1.0, y=0.5, yaw=math.pi / 2))
    assert r.success and h.link.poses == [(10000, 5000, 9000)]


def test_services_fail_when_not_connected():
    hh = Harness()
    try:
        r = hh.call(Trigger, "/romi/estop", Trigger.Request())
        assert not r.success and "not connected" in r.message
    finally:
        hh.close()


# --- actions ------------------------------------------------------------------------

def move_goal(tok, **kw):
    g = Move.Goal()
    g.mode = kw.pop("mode", Move.Goal.MODE_BODY)
    g.claim_token = tok
    for k, v in kw.items():
        setattr(g, k, v)
    return g


def test_move_completes_done_with_feedback(h):
    tok = h.claim("alice").token
    res, fb = h.action(Move, "/romi/move", move_goal(tok, distance=0.2, cruise=0.2))
    assert res.status == 4 and res.result.reason == Move.Goal.REASON_DONE   # SUCCEEDED
    assert h.link.of_type(Seg)


def test_move_rejected_without_token_and_over_limit_and_when_not_ready(h):
    res, _ = h.action(Move, "/romi/move", move_goal("nope", distance=0.2))
    assert res.result.reason == Move.Goal.REASON_REJECTED and "claim" in res.result.message
    tok = h.claim("alice").token
    res, _ = h.action(Move, "/romi/move", move_goal(tok, distance=0.2, cruise=9.0))
    assert res.result.reason == Move.Goal.REASON_REJECTED and "limit" in res.result.message
    assert not h.link.of_type(Seg)


def test_chain_two_moves_in_order_and_replace_aborts(h):
    tok = h.claim("alice", 30).token
    h.link.auto_seg_done = False
    ac, gh1, _ = h.action(Move, "/romi/move", move_goal(tok, distance=0.3, cruise=0.2), send_only=True)
    gf2 = ac.send_goal_async(move_goal(tok, distance=0.3, cruise=0.2))
    wait_for(gf2.done)
    gh2 = gf2.result()
    gf3 = ac.send_goal_async(move_goal(tok, distance=0.1, cruise=0.2, replace=True))
    wait_for(gf3.done)
    r1 = gh1.get_result_async()
    r2 = gh2.get_result_async()
    wait_for(lambda: r1.done() and r2.done())
    assert r1.result().result.reason == Move.Goal.REASON_ABORTED
    assert r2.result().result.reason == Move.Goal.REASON_ABORTED
    h.link.auto_seg_done = True


def test_stop_ends_goal_with_reason_stop(h):
    tok = h.claim("alice", 30).token
    h.link.auto_seg_done = False
    ac, gh, fb = h.action(Move, "/romi/move", move_goal(tok, distance=1.0, cruise=0.2),
                          send_only=True)
    wait_for(lambda: h.link.of_type(Seg))
    wait_for(lambda: fb)
    h.call(Trigger, "/romi/stop", Trigger.Request())
    rf = gh.get_result_async()
    wait_for(rf.done)
    assert rf.result().result.reason == Move.Goal.REASON_STOP
    assert fb


def test_goto_rejects_and_runs(h):
    tok = h.claim("alice", 30).token
    g = GoTo.Goal(frame=GoTo.Goal.FRAME_ROBOT, x=0.3, y=0.0, speed=9.0, claim_token=tok)
    res, _ = h.action(GoTo, "/romi/go_to", g)
    assert res.result.reason == GoTo.Goal.REASON_REJECTED and "limit" in res.result.message
    g = GoTo.Goal(frame=GoTo.Goal.FRAME_ROBOT, x=0.3, y=0.0, speed=0.2, arrive=0.02,
                  claim_token=tok, timeout=0.6)
    res, fb = h.action(GoTo, "/romi/go_to", g)
    # the fake robot never moves, so the planner times the goal out
    assert res.result.reason == GoTo.Goal.REASON_TIMEOUT
    assert h.link.of_type(Seg)


def test_not_connected_rejects_goals():
    hh = Harness()
    try:
        tok = hh.claim("a").token
        res, _ = hh.action(Move, "/romi/move", move_goal(tok, distance=0.1))
        assert res.result.reason == Move.Goal.REASON_REJECTED
        assert "not connected" in res.result.message
    finally:
        hh.close()


def test_defers_motion_while_gyro_calibrating():
    hh = Harness()
    try:
        hh.connect(ready=False)
        tok = hh.claim("a").token
        res, _ = hh.action(Move, "/romi/move", move_goal(tok, distance=0.1))
        assert res.result.reason == Move.Goal.REASON_REJECTED and "not ready" in res.result.message
        hh.link.flags = 0
        time.sleep(0.2)
        res, _ = hh.action(Move, "/romi/move", move_goal(tok, distance=0.1, cruise=0.2))
        assert res.result.reason == Move.Goal.REASON_DONE
    finally:
        hh.close()


def test_link_loss_aborts_goal(h):
    tok = h.claim("alice", 30).token
    h.link.auto_seg_done = False
    ac, gh, _ = h.action(Move, "/romi/move", move_goal(tok, distance=1.0, cruise=0.2),
                         send_only=True)
    wait_for(lambda: h.link.of_type(Seg))
    h.link.set_state(LinkState.NO_ROBOT, "cable pulled")
    rf = gh.get_result_async()
    wait_for(rf.done)
    assert rf.result().result.reason == Move.Goal.REASON_ABORTED


def test_queue_full_rejection_is_resent(h):
    tok = h.claim("alice", 30).token
    h.link.ack_status = 2      # QUEUE_FULL: planner holds the segment and resends
    ac, gh, _ = h.action(Move, "/romi/move", move_goal(tok, distance=0.2, cruise=0.2),
                         send_only=True)
    wait_for(lambda: len(h.link.of_type(Seg)) >= 2)
    h.link.ack_status = 0
    rf = gh.get_result_async()
    wait_for(rf.done, 10)
    assert rf.result().result.reason == Move.Goal.REASON_DONE


def test_default_params_match_firmware_facts(h):
    cfg = h.link.config
    assert cfg.timeout_margin == 50
    assert h.node._limits.queue_depth == 4


def test_link_config_tolerates_a_telemetry_gap(h):
    """dead_link_ms (default 1000) becomes the link client's dead_link_periods:
    50 periods of 20 ms, not romi_link's 10 (200 ms), which aborted motion on a
    loaded machine against the simulated robot."""
    cfg = h.link.config
    assert cfg.tlm_period == 20
    assert cfg.dead_link_periods == 50


def test_telemetry_is_stamped_when_received_not_when_processed(h):
    """Messages carry the frame's reception time (rx_time on the link's monotonic
    clock), so a frame that waited 0.3 s in the queue is stamped 0.3 s ago."""
    imu = h.sub(Imu, "/romi/imu")
    h.link.fast_kw = dict(rx_time=time.monotonic() - 0.3)
    wait_for(lambda: imu)
    age = (h.client.get_clock().now() -
           rclpy.time.Time.from_msg(imu[0].header.stamp)).nanoseconds * 1e-9
    assert 0.25 < age < 0.9, age
