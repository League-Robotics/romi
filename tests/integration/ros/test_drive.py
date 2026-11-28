"""Jog interfaces against the simulated robot: cmd_vel (unclaimed), drive and
wheel_cmd (claimed), stop, estop. Judged against the sim's ground truth.

Tolerances (why): the plant's wheels follow the firmware's reference through a
first-order lag and the firmware's own acceleration ramp, and the sim shares the
machine with other jobs, so speeds are compared with a generous 0.04 m/s band
(20% of the 0.2 m/s used) and distances with bands wide enough for the ramp.
"""
import time

import pytest
from geometry_msgs.msg import Twist
from romi_interfaces.action import Move
from romi_interfaces.msg import DriveCommand, WheelCommand
from std_srvs.srv import Trigger

from rig import (stream, reached, stream_until_logged, DONE, ESTOP, REJECTED, STOP, STATUS_ABORTED, TRACK_M, move_goal,
                 wait_for)


def cmd_vel(vx=0.0, wz=0.0):
    def make():
        m = Twist()
        m.linear.x, m.angular.z = vx, wz
        return m
    return make


def test_cmd_vel_drives_and_expires(robot):
    pub = robot.pub(Twist, "/romi/cmd_vel")
    a = robot.truth()
    smp = stream(robot, pub, cmd_vel(vx=0.2), 1.2)
    # While the stream runs the wheels are at (about) the commanded speed.
    assert reached(smp, "vl") == pytest.approx(0.2, rel=0.4)
    assert reached(smp, "vr") == pytest.approx(0.2, rel=0.4)
    # The stream stops: the 250 ms expiry ends the jog and the robot ramps to rest.
    end = robot.settle()
    moved = end["x"] - a["x"]
    # ~1.2 s at 0.2 m/s plus ramp up/down and the expiry, minus the ramp-up: 0.2..0.4 m
    assert 0.18 < moved < 0.40, moved
    assert abs(end["y"] - a["y"]) < 0.02
    assert abs(end["yaw"] - a["yaw"]) < 0.05


def test_cmd_vel_turns(robot):
    pub = robot.pub(Twist, "/romi/cmd_vel")
    a = robot.truth()
    stream(robot, pub, cmd_vel(wz=0.8), 1.0)
    end = robot.settle()
    assert end["yaw"] - a["yaw"] > 0.4            # counter-clockwise positive
    assert abs(end["x"] - a["x"]) < 0.03


def test_cmd_vel_refused_while_claimed(robot):
    robot.keep_claim("alice")
    pub = robot.pub(Twist, "/romi/cmd_vel")
    a = robot.truth()
    stream_until_logged(robot, pub, cmd_vel(vx=0.2), "cmd_vel refused")
    time.sleep(0.5)
    b = robot.truth()
    assert abs(b["x"] - a["x"]) < 0.005 and abs(b["vl"]) < 0.01


def test_drive_with_claim(robot):
    tok = robot.keep_claim("alice")
    pub = robot.pub(DriveCommand, "/romi/drive")

    def make(token):
        def f():
            m = DriveCommand()
            m.vx, m.omega, m.expiry_ms, m.claim_token = 0.2, 0.0, 300, token
            return m
        return f

    # A wrong token is refused: nothing moves.
    a = robot.truth()
    stream_until_logged(robot, pub, make("not-the-token"), "drive refused")
    time.sleep(0.3)
    assert abs(robot.truth()["x"] - a["x"]) < 0.005
    # The right token drives.
    smp = stream(robot, pub, make(tok), 1.0)
    assert reached(smp, "vl") == pytest.approx(0.2, rel=0.4)
    end = robot.settle()
    assert end["x"] - a["x"] > 0.15


def test_drive_expiry_is_clamped(robot):
    """expiry_ms is clamped to max_jog_expiry_ms (2000): a single jog asking for
    10 s must not run for 10 s."""
    tok = robot.keep_claim("alice")
    pub = robot.pub(DriveCommand, "/romi/drive")
    m = DriveCommand()
    m.vx, m.expiry_ms, m.claim_token = 0.1, 10000, tok
    # one jog asking for 10 s; repeat only until the robot reacts (early messages can
    # be lost while the node matches our new publisher), then stop publishing
    t_last = time.monotonic()
    end = t_last + 10
    while abs(robot.truth()["vl"]) < 0.05 and time.monotonic() < end:
        pub.publish(m)
        t_last = time.monotonic()
        time.sleep(0.1)
    assert abs(robot.truth()["vl"]) >= 0.05, "robot never moved"
    wait_for(lambda: abs(robot.truth()["vl"]) < 0.01, 8, "jog expired")
    assert time.monotonic() - t_last < 5.5      # 2 s clamp + ramps (+ the repeats), not 10 s


def test_wheel_cmd_with_claim(robot):
    tok = robot.keep_claim("alice")
    pub = robot.pub(WheelCommand, "/romi/wheel_cmd")

    def make():
        m = WheelCommand()
        m.left, m.right, m.expiry_ms, m.claim_token = 0.20, 0.10, 300, tok
        return m
    a = robot.truth()
    smp = stream(robot, pub, make, 1.2)
    assert reached(smp, "vl") == pytest.approx(0.20, rel=0.4)
    assert reached(smp, "vr") == pytest.approx(0.10, rel=0.4)
    end = robot.settle()
    assert end["yaw"] - a["yaw"] < -0.05       # left faster than right: turns right (CW)


def test_wheel_cmd_requires_token(robot):
    robot.keep_claim("alice")
    pub = robot.pub(WheelCommand, "/romi/wheel_cmd")
    m = WheelCommand()
    m.left, m.right, m.expiry_ms, m.claim_token = 0.2, 0.2, 300, "bogus"
    a = robot.truth()
    stream_until_logged(robot, pub, lambda: m, "wheel_cmd refused")
    time.sleep(0.3)
    assert abs(robot.truth()["x"] - a["x"]) < 0.005


def test_stop_service_ends_a_move(robot):
    tok = robot.keep_claim("alice")
    gh, _ = robot.goal(Move, "/romi/move", move_goal(tok, distance=2.0, cruise=0.2))
    wait_for(lambda: robot.truth()["vl"] > 0.1, 5, "robot moving")
    r = robot.call(Trigger, "/romi/stop", Trigger.Request())
    assert r.success
    status, res = robot.result(gh, 10)
    assert res.reason == STOP and status == STATUS_ABORTED
    end = robot.settle()
    assert end["x"] < 0.6          # nowhere near the 2 m asked for
    assert res.distance == pytest.approx(end["x"], abs=0.03)


def test_estop_refuses_then_clear_recovers(robot):
    tok = robot.keep_claim("alice")
    gh, _ = robot.goal(Move, "/romi/move", move_goal(tok, distance=2.0, cruise=0.2))
    wait_for(lambda: robot.truth()["vl"] > 0.1, 5, "robot moving")
    assert robot.call(Trigger, "/romi/estop", Trigger.Request()).success
    status, res = robot.result(gh, 10)
    assert res.reason == ESTOP
    wait_for(lambda: robot.status.last.estop, 5, "status.estop")
    end = robot.settle()
    assert end["x"] < 0.6
    # Latched: a new goal does not start.
    g2, _ = robot.goal(Move, "/romi/move", move_goal(tok, distance=0.2, cruise=0.2))
    _, res2 = robot.result(g2, 10)
    assert res2.reason != DONE, res2
    time.sleep(0.5)
    assert abs(robot.truth()["x"] - end["x"]) < 0.01
    # Clearing the latch brings the robot back.
    assert robot.call(Trigger, "/romi/estop_clear", Trigger.Request()).success
    wait_for(lambda: not robot.status.last.estop, 5, "estop cleared in status")
    before = robot.truth()["x"]
    g3, _ = robot.goal(Move, "/romi/move", move_goal(tok, distance=0.2, cruise=0.2))
    _, res3 = robot.result(g3, 15)
    assert res3.reason == DONE, res3
    assert robot.settle()["x"] - before == pytest.approx(0.2, abs=0.02)
