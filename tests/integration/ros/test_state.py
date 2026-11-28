"""Republished state against ground truth: odom and TF pose, imu, joint_states,
encoders, battery, buttons, bump; plus set_pose and leds.

Tolerances: the 32U4's pose is dead reckoning from quantised encoders (one
count = 0.15 mm) and a gyro-fused yaw, the truth is the plant's real pose, and
a sample is only compared after `settle()` (or against the extreme of the
whole run), so 15 mm / 0.05 rad covers drift, the wheel swing-back after a stop
and scheduling jitter on a loaded machine.
"""
import math
import statistics
import threading
import time

import pytest
from nav_msgs.msg import Odometry
from romi_interfaces.msg import Bump, Encoders, Leds
from romi_interfaces.srv import SetPose
from romi_interfaces.action import Move
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import UInt8MultiArray
from tf2_msgs.msg import TFMessage

from rig import DONE, TRACK_M, move_goal, wait_for, wrap_pi, LATCHED

WHEEL_R = 0.035
CPR = 1440.0
G = 9.80665


def yaw_of(q):
    return 2.0 * math.atan2(q.z, q.w)


@pytest.fixture
def claimed(robot):
    robot.token = robot.keep_claim("alice", lease=3.0)
    return robot


def drive(r, **kw):
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, **kw))
    assert r.result(gh, 40)[1].reason == DONE


def test_odom_and_tf_match_truth(claimed):
    r = claimed
    odom = r.sub(Odometry, "/romi/odom")
    tf = r.sub(TFMessage, "/tf", qos=10)
    drive(r, distance=0.3, cruise=0.2)
    drive(r, rotation=math.pi / 2, cruise=0.2)
    drive(r, distance=0.2, cruise=0.2)
    t = r.settle()
    time.sleep(0.2)                              # a fresh message after the robot is at rest
    o = odom.last
    assert o.header.frame_id == "romi/odom" and o.child_frame_id == "romi/base_link"
    assert o.pose.pose.position.x == pytest.approx(t["x"], abs=0.015)
    assert o.pose.pose.position.y == pytest.approx(t["y"], abs=0.015)
    assert wrap_pi(yaw_of(o.pose.pose.orientation) - t["yaw"]) == pytest.approx(0.0, abs=0.05)
    # the robot really went 0.3 m, turned left and went 0.2 m: x~0.3, y~0.2
    assert (t["x"], t["y"]) == pytest.approx((0.3, 0.2), abs=0.03)
    # TF odom -> base_link agrees with the odometry message
    last = [x for m in tf.msgs for x in m.transforms
            if x.header.frame_id == "romi/odom" and x.child_frame_id == "romi/base_link"][-1]
    assert last.transform.translation.x == pytest.approx(t["x"], abs=0.015)
    assert last.transform.translation.y == pytest.approx(t["y"], abs=0.015)
    assert wrap_pi(yaw_of(last.transform.rotation) - t["yaw"]) == pytest.approx(0.0, abs=0.05)


def test_odom_twist_during_motion(claimed):
    r = claimed
    odom = r.sub(Odometry, "/romi/odom")
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=1.0, cruise=0.2))
    wait_for(lambda: r.truth()["vl"] > 0.1, 10, "robot moving")
    time.sleep(0.8)        # the wheels overshoot ~25% on the ramp up (0.256 m/s); settle first
    truth = r.truth()
    assert odom.last.twist.twist.linear.x == pytest.approx(0.2, abs=0.04)
    assert truth["vl"] == pytest.approx(0.2, abs=0.04)
    r.result(gh, 30)


def test_joint_states_and_encoders_match_truth(claimed):
    r = claimed
    joints = r.sub(JointState, "/romi/joint_states")
    enc = r.sub(Encoders, "/romi/encoders")
    drive(r, distance=0.3, cruise=0.2)
    drive(r, rotation=math.pi / 2, cruise=0.2)
    r.settle()
    time.sleep(0.2)
    arc = TRACK_M / 2 * math.pi / 2                     # wheel travel in the pivot
    exp_l, exp_r = 0.3 - arc, 0.3 + arc
    j = joints.last
    assert list(j.name) == ["left_wheel_joint", "right_wheel_joint"]
    assert j.position[0] * WHEEL_R == pytest.approx(exp_l, abs=0.02)
    assert j.position[1] * WHEEL_R == pytest.approx(exp_r, abs=0.02)
    e = enc.last
    counts_per_m = CPR / (math.pi * 0.070)
    assert e.left_count / counts_per_m == pytest.approx(exp_l, abs=0.02)
    assert e.right_count / counts_per_m == pytest.approx(exp_r, abs=0.02)
    assert abs(e.left_velocity) < 0.02 and abs(j.velocity[0]) < 0.5      # one count in a 30 ms window is 0.14 rad/s


def test_wheel_speeds_match_truth_in_motion(claimed):
    r = claimed
    joints = r.sub(JointState, "/romi/joint_states")
    enc = r.sub(Encoders, "/romi/encoders")
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=1.0, cruise=0.2))
    wait_for(lambda: r.truth()["vl"] > 0.1, 10, "robot moving")
    time.sleep(0.8)        # the wheels overshoot ~25% on the ramp up; compare at steady speed
    t = r.truth()
    e, j = enc.last, joints.last
    assert e.left_velocity == pytest.approx(t["vl"], abs=0.04)
    assert e.right_velocity == pytest.approx(t["vr"], abs=0.04)
    assert e.left_reference == pytest.approx(0.2, abs=0.04)
    assert j.velocity[0] * WHEEL_R == pytest.approx(t["vl"], abs=0.04)
    r.result(gh, 30)


def test_imu_at_rest_and_in_a_turn(claimed):
    r = claimed
    imu = r.sub(Imu, "/romi/imu")
    wait_for(lambda: len(imu.msgs) > 10, 5, "imu messages")
    time.sleep(0.3)
    m = imu.last
    assert m.header.frame_id == "romi/base_link"
    assert m.linear_acceleration.z == pytest.approx(G, abs=0.6)       # +1 g at rest
    assert abs(m.linear_acceleration.x) < 0.6 and abs(m.linear_acceleration.y) < 0.6
    assert abs(m.angular_velocity.z) < 0.05
    # A left pivot of pi: the gyro's rate while turning matches the true rate. Medians,
    # not integrals or peaks: sensor-data (best effort) messages are dropped in bursts on a
    # loaded machine, and the wheels overshoot ~25% on the ramp-up.
    n0 = len(imu.msgs)
    truth_rates = []
    stop = threading.Event()

    def sample():
        while not stop.is_set():
            s = r.feed.read(0.2)             # the truth feed has its own socket
            if s:
                truth_rates.append((s["vr"] - s["vl"]) / TRACK_M)      # true yaw rate of the plant
    th = threading.Thread(target=sample, daemon=True)
    th.start()
    y0 = r.truth()["yaw"]
    drive(r, rotation=math.pi, cruise=0.2)
    y1 = r.settle()["yaw"]
    stop.set()
    th.join(2)
    assert y1 - y0 == pytest.approx(math.pi, abs=0.08)
    gyro = [m.angular_velocity.z for m in imu.msgs[n0:]]
    turning_gyro = [x for x in gyro if x > 1.5]
    turning_truth = [x for x in truth_rates if x > 1.5]
    assert len(turning_gyro) >= 5 and len(turning_truth) >= 5
    assert statistics.median(turning_gyro) == pytest.approx(statistics.median(turning_truth),
                                                            rel=0.15)


def test_battery_matches_the_simulated_supply(robot):
    batt = robot.sub(BatteryState, "/romi/battery")
    wait_for(lambda: batt.last, 5, "battery message")
    assert batt.last.voltage == pytest.approx(7.5, abs=0.1)          # sim default 7500 mV
    robot.sim.inject_battery(6800)
    wait_for(lambda: abs(batt.last.voltage - 6.8) < 0.1, 5, "voltage to follow")        # 1 Hz frame
    assert math.isnan(batt.last.percentage) and batt.last.present


def test_buttons(robot):
    btn = robot.sub(UInt8MultiArray, "/romi/buttons")
    wait_for(lambda: btn.last, 5, "buttons message")
    assert list(btn.last.data) == [0, 0, 0]
    robot.sim.inject_buttons(0b101)                                   # A and C
    wait_for(lambda: list(btn.last.data) == [1, 0, 1], 5, "buttons A and C")
    robot.sim.inject_buttons(0b010)
    wait_for(lambda: list(btn.last.data) == [0, 1, 0], 5, "button B")


def test_push_gives_exactly_one_bump(robot):
    bump = robot.sub(Bump, "/romi/bump", qos=10)
    time.sleep(2.5)                                    # the baseline slow frame has passed
    assert not bump.msgs
    robot.sim.inject_push(vx=0.4)                      # a shove the wheels did not cause
    wait_for(lambda: bump.msgs, 5, "a bump message")  # derived from the 1 Hz slow frame
    time.sleep(3.0)                                    # ... and no repeat for the same event
    assert len(bump.msgs) == 1, [(b.kind, b.count) for b in bump.msgs]
    b = bump.msgs[0]
    assert b.kind in (Bump.KIND_IMPACT, Bump.KIND_SKID) and b.count == 1 and b.peak != 0


def test_set_pose_moves_the_odometry_frame(claimed):
    r = claimed
    odom = r.sub(Odometry, "/romi/odom")
    wait_for(lambda: odom.last is not None, 15, "the first odometry message")
    res = r.call(SetPose, "/romi/set_pose", SetPose.Request(x=1.0, y=-0.5, yaw=0.5))
    assert res.success, res.message
    wait_for(lambda: abs(odom.last.pose.pose.position.x - 1.0) < 0.01, 5, "odom at new pose")
    assert odom.last.pose.pose.position.y == pytest.approx(-0.5, abs=0.01)
    assert yaw_of(odom.last.pose.pose.orientation) == pytest.approx(0.5, abs=0.02)
    assert abs(r.truth()["x"]) < 0.01                   # the plant itself did not move


def test_leds(robot):
    pub = robot.pub(Leds, "/romi/leds")

    def set_leds(mask, values, expect):
        m = Leds()
        m.mask, m.values = mask, values

        def effect():                  # idempotent: repeat until the node has matched us
            pub.publish(m)
            time.sleep(0.1)
            return robot.truth()["leds"] == expect
        wait_for(effect, 10, f"leds {expect:03b}")
    set_leds(0b011, 0b001, 0b001)
    set_leds(0b100, 0b100, 0b101)
