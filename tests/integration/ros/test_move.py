"""Move and go_to actions against the simulated robot, judged by ground truth.

Tolerances: the firmware stops on its own odometry, the plant has a motor lag
and the wheels swing back slightly after a stop, so after `settle()` straight
distance is within 15 mm (5% of 0.3 m) and yaw within 0.05 rad (~3 degrees) of
what was asked; the result's `distance` comes from odometry and is compared to
the truth with the same bands.
"""
import math
import time

import pytest
from romi_interfaces.action import GoTo, Move

from rig import (ABORTED, DONE, REJECTED, STATUS_ABORTED, STATUS_CANCELED, STATUS_SUCCEEDED,
                 STOP, TIMEOUT, TRACK_M, goto_goal, move_goal, wait_for, wrap_pi)

D_TOL = 0.015
YAW_TOL = 0.05


@pytest.fixture
def claimed(robot):
    robot.token = robot.keep_claim("alice", lease=3.0)
    return robot


def run(r, **kw):
    gh, fb = r.goal(Move, "/romi/move", move_goal(r.token, **kw))
    status, res = r.result(gh, 40)
    return status, res, fb


def test_straight_forward_and_back(claimed):
    r = claimed
    a = r.truth()
    status, res, fb = run(r, distance=0.3, cruise=0.2)
    assert status == STATUS_SUCCEEDED and res.reason == DONE
    b = r.settle()
    assert math.hypot(b["x"] - a["x"], b["y"] - a["y"]) == pytest.approx(0.3, abs=D_TOL)
    assert abs(wrap_pi(b["yaw"] - a["yaw"])) < YAW_TOL
    assert res.distance == pytest.approx(0.3, abs=D_TOL)
    assert len(fb) >= 3                                   # feedback ~10 Hz while moving
    assert fb[-1].distance == pytest.approx(0.3, abs=D_TOL)
    status, res, _ = run(r, distance=-0.2, cruise=0.2)
    assert res.reason == DONE
    c = r.settle()
    assert c["x"] - b["x"] == pytest.approx(-0.2, abs=D_TOL)


def test_pivot_in_place(claimed):
    r = claimed
    a = r.truth()
    status, res, _ = run(r, rotation=math.pi / 2, cruise=0.2)
    assert res.reason == DONE and status == STATUS_SUCCEEDED
    b = r.settle()
    assert b["yaw"] - a["yaw"] == pytest.approx(math.pi / 2, abs=YAW_TOL)
    assert math.hypot(b["x"] - a["x"], b["y"] - a["y"]) < 0.01
    assert res.rotation == pytest.approx(math.pi / 2, abs=YAW_TOL)
    status, res, _ = run(r, rotation=-math.pi / 2, cruise=0.2)       # clockwise
    assert res.reason == DONE
    assert r.settle()["yaw"] - a["yaw"] == pytest.approx(0.0, abs=YAW_TOL)


def test_arc(claimed):
    r = claimed
    a = r.truth()
    # 0.3 m along the heading while turning through 0.8 rad (a left arc).
    status, res, _ = run(r, distance=0.3, rotation=0.8, cruise=0.2)
    assert res.reason == DONE
    b = r.settle()
    assert b["yaw"] - a["yaw"] == pytest.approx(0.8, abs=YAW_TOL)
    # Chord of an arc of arc length 0.3 and angle 0.8: 2 R sin(th/2), R = 0.3/0.8.
    R = 0.3 / 0.8
    chord = 2 * R * math.sin(0.4)
    assert math.hypot(b["x"] - a["x"], b["y"] - a["y"]) == pytest.approx(chord, abs=0.02)
    assert b["y"] - a["y"] > 0.02                         # curved to the left


def test_wheel_mode(claimed):
    r = claimed
    a = r.truth()
    status, res, _ = run(r, mode=Move.Goal.MODE_WHEELS, left_distance=0.2,
                         right_distance=0.1, cruise=0.2)
    assert res.reason == DONE
    b = r.settle()
    # Each wheel travels its own distance: body advances by the mean, turns by (R-L)/track.
    assert b["x"] - a["x"] == pytest.approx(0.15, abs=0.03)
    assert b["yaw"] - a["yaw"] == pytest.approx((0.1 - 0.2) / TRACK_M, abs=0.08)


def test_chain_completes_in_order(claimed):
    r = claimed
    a = r.truth()
    gh = []
    for _ in range(3):                                      # chain (replace = false)
        gh.append(r.goal(Move, "/romi/move", move_goal(r.token, distance=0.1, cruise=0.2))[0])
    done_at = []
    for g in gh:
        status, res = r.result(g, 40)
        assert res.reason == DONE and status == STATUS_SUCCEEDED, res
        done_at.append(time.monotonic())
    assert done_at == sorted(done_at)
    b = r.settle()
    assert b["x"] - a["x"] == pytest.approx(0.3, abs=0.03)


def test_chain_longer_than_the_queue(claimed):
    """More goals than the firmware queue holds (4 incl. in progress): the
    planner feeds the rest as room appears; every goal completes."""
    r = claimed
    a = r.truth()
    gh = [r.goal(Move, "/romi/move", move_goal(r.token, distance=0.05, cruise=0.2))[0]
          for _ in range(7)]
    for g in gh:
        status, res = r.result(g, 60)
        assert res.reason == DONE, res
    assert r.settle()["x"] - a["x"] == pytest.approx(0.35, abs=0.04)


def test_replace_aborts_the_running_goal(claimed):
    r = claimed
    a = r.truth()
    g1, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=2.0, cruise=0.2))
    wait_for(lambda: r.truth()["x"] > a["x"] + 0.05, 10, "first move under way")
    g2, _ = r.goal(Move, "/romi/move", move_goal(r.token, rotation=0.5, cruise=0.2,
                                                  replace=True))
    s1, res1 = r.result(g1, 20)
    assert res1.reason == ABORTED and s1 == STATUS_ABORTED, res1
    s2, res2 = r.result(g2, 30)
    assert res2.reason == DONE, res2
    b = r.settle()
    assert b["x"] - a["x"] < 1.0                           # the 2 m was abandoned
    assert b["yaw"] - a["yaw"] == pytest.approx(0.5, abs=0.1)


def test_cancel_stops_the_robot(claimed):
    r = claimed
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=2.0, cruise=0.2))
    wait_for(lambda: r.truth()["vl"] > 0.1, 10, "robot moving")
    gh.cancel_goal_async()
    status, res = r.result(gh, 10)
    assert res.reason == STOP and status == STATUS_CANCELED
    assert r.settle()["x"] < 0.8


def test_timeout_reason(claimed):
    """An explicit timeout shorter than the profile ends the goal with TIMEOUT."""
    r = claimed
    status, res, _ = run(r, distance=1.0, cruise=0.2, timeout=1.0)
    assert res.reason == TIMEOUT and status == STATUS_ABORTED, res
    assert r.settle()["x"] < 0.6


def test_rejections(claimed):
    r = claimed
    # wrong token
    gh, _ = r.goal(Move, "/romi/move", move_goal("wrong", distance=0.1))
    _, res = r.result(gh, 5)
    assert res.reason == REJECTED and "claim" in res.message.lower() or "token" in res.message.lower()
    # beyond the limits (max_wheel_speed 0.5 m/s)
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.1, cruise=3.0))
    status, res = r.result(gh, 5)
    assert res.reason == REJECTED and status == STATUS_ABORTED
    assert abs(r.truth()["x"]) < 0.005                      # nothing moved


def test_not_ready_while_gyro_calibrates(make_rig):
    """Right after (re)boot the 32U4 calibrates the gyro; goals are refused
    rather than started late. (With the IMU failed the calibration window
    lasts ~1.5 s instead of ~0.5 s, long enough to hit reliably.)"""
    from romi_proto.messages import FastFlag
    r = make_rig()
    tok = r.keep_claim("alice", 30)
    r.sim.inject_imu_fail(True)
    r.sim.reset()
    wait_for(lambda: r.status.last.flags & int(FastFlag.GYRO_CALIBRATING), 10, "calibrating flag")
    gh, _ = r.goal(Move, "/romi/move", move_goal(tok, distance=0.1))
    _, res = r.result(gh, 5)
    assert res.reason == REJECTED and "not ready" in res.message, res
    r.sim.faults_clear()
    wait_for(lambda: not r.status.last.flags & int(FastFlag.GYRO_CALIBRATING |
                                                   FastFlag.IMU_FAULT), 15, "robot ready")
    gh, _ = r.goal(Move, "/romi/move", move_goal(tok, distance=0.1, cruise=0.2))
    assert r.result(gh, 20)[1].reason == DONE


# --- go_to ---------------------------------------------------------------------

def test_go_to_world_frame_arrives(claimed):
    r = claimed
    gh, fb = r.goal(GoTo, "/romi/go_to", goto_goal(r.token, frame=GoTo.Goal.FRAME_WORLD,
                                                    x=0.4, y=0.2, speed=0.2, arrive=0.03))
    status, res = r.result(gh, 40)
    assert res.reason == DONE and status == STATUS_SUCCEEDED, res
    b = r.settle()
    assert math.hypot(b["x"] - 0.4, b["y"] - 0.2) < 0.05
    assert math.hypot(res.x - 0.4, res.y - 0.2) < 0.05
    assert fb and fb[-1].distance_remaining < 0.1


def test_go_to_robot_frame_arrives_from_a_turned_start(claimed):
    r = claimed
    run(r, rotation=math.pi / 2, cruise=0.2)                # face +y first
    a = r.settle()
    gh, _ = r.goal(GoTo, "/romi/go_to", goto_goal(r.token, frame=GoTo.Goal.FRAME_ROBOT,
                                                   x=0.3, y=0.0, speed=0.2, arrive=0.03))
    status, res = r.result(gh, 40)
    assert res.reason == DONE, res
    b = r.settle()
    # 0.3 m straight ahead of a robot facing +y: world (x, y + 0.3)
    assert math.hypot(b["x"] - a["x"], b["y"] - (a["y"] + 0.3)) < 0.05


def test_go_to_replace_and_timeout(claimed):
    r = claimed
    g1, _ = r.goal(GoTo, "/romi/go_to", goto_goal(r.token, frame=GoTo.Goal.FRAME_WORLD,
                                                   x=2.0, y=0.0, speed=0.2))
    wait_for(lambda: r.truth()["x"] > 0.05, 10, "go_to under way")
    g2, _ = r.goal(GoTo, "/romi/go_to", goto_goal(r.token, frame=GoTo.Goal.FRAME_WORLD,
                                                   x=0.5, y=0.0, speed=0.2, replace=True))
    assert r.result(g1, 20)[1].reason == ABORTED
    assert r.result(g2, 40)[1].reason == DONE
    # an unreachable deadline gives TIMEOUT
    g3, _ = r.goal(GoTo, "/romi/go_to", goto_goal(r.token, frame=GoTo.Goal.FRAME_WORLD,
                                                   x=3.0, y=0.0, speed=0.2, timeout=1.0))
    assert r.result(g3, 20)[1].reason == TIMEOUT
