"""Fault runs end to end: faults are injected into the running simulator over its
TCP control channel while the ROS client drives the stack in the other containers.

Corrupted link, dropped link mid-move, stalled wheel (the move must end timeout:
the firmware ends a blocked segment with TIMEOUT, ticket 003), and a push.
"""
import time

import pytest
from romi_interfaces.action import Move
from romi_interfaces.msg import Bump, RomiStatus

from e2e import ABORTED, DONE, REJECTED, STATUS_ABORTED, TIMEOUT, move_goal, wait_for
from test_motion import rel, run_move


def test_corrupted_link_still_gets_there(robot, token):
    """0.1% of the bytes flipped in both directions (about one 50-byte telemetry
    frame in twenty is damaged): checksums reject bad frames, commands are resent
    until acknowledged, so three moves of 0.3 m still add up to 0.9 m."""
    robot.sim.corrupt(0.001)
    a = robot.truth()
    for _ in range(3):
        status, res, _ = run_move(robot, token, distance=0.3, cruise=0.2, timeout=40.0)
        assert res.reason == DONE, res
    end = robot.settle()
    robot.sim.faults_clear()
    assert rel(a, end)[0] == pytest.approx(0.9, abs=0.06)
    assert robot.status.last.link == RomiStatus.LINK_CONNECTED
    wait_for(lambda: robot.status.last.lost_frames > 0, 10, "lost telemetry frames to be counted")


@pytest.mark.xfail(strict=False, reason=(
    "ticket 006 (reopened): the planner's stale-queue resync mis-finishes moves under "
    ">= 0.3% byte corruption (a SEG waiting for its ACK is taken for one whose SEG_DONE "
    "was lost, so the goal ends DONE early). Turns green when the fix merges."))
def test_heavily_corrupted_link_moves_exactly(robot, token):
    robot.sim.corrupt(0.003)
    a = robot.truth()
    for _ in range(2):
        status, res, _ = run_move(robot, token, distance=0.3, cruise=0.2, timeout=40.0)
        assert res.reason == DONE, res
    end = robot.settle()
    robot.sim.faults_clear()
    assert rel(a, end)[0] == pytest.approx(0.6, abs=0.04)


def test_dropped_link_mid_move_then_reconnect(robot, token):
    gh, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=1.5, cruise=0.2))
    wait_for(lambda: robot.truth()["vl"] > 0.1, 15, "moving")
    robot.sim.link_close()
    # The node notices, reports it, and finishes the goal as aborted ("link lost").
    wait_for(lambda: robot.status.last.link != RomiStatus.LINK_CONNECTED, 15, "status to drop")
    status, res = robot.result(gh, 15)
    assert res.reason == ABORTED and status == STATUS_ABORTED and "link" in res.message
    robot.sim.link_open()
    robot.wait_connected(timeout=90)             # reconnects by itself
    robot.settle(timeout=30)
    status, res, _ = run_move(robot, token, distance=0.1, cruise=0.2)
    assert res.reason == DONE


def test_usb_drop_fails_over_to_the_uart(robot, token):
    """The stack runs romi_base in link_mode auto, as on the robot: with only the
    USB port hung up it finds the 32U4 on the UART and carries on."""
    robot.sim.link_close("usb")
    wait_for(lambda: robot.status.last.link == RomiStatus.LINK_CONNECTED and
             robot.status.last.port == "uart", 60, "link CONNECTED on the uart")
    robot.sim.link_open("usb")
    robot.wait_connected(timeout=60)
    robot.settle(timeout=30)
    status, res, _ = run_move(robot, token, distance=0.1, cruise=0.2)
    assert res.reason == DONE


def test_a_goal_while_the_link_is_down_is_refused(robot, token):
    robot.sim.link_close()
    wait_for(lambda: robot.status.last.link != RomiStatus.LINK_CONNECTED, 15, "status to drop")
    status, res, _ = run_move(robot, token, distance=0.1)
    assert res.reason == REJECTED and "not connected" in res.message
    robot.sim.link_open()
    robot.wait_connected(timeout=90)


def test_stalled_wheel_ends_in_timeout(robot, token):
    """Both wheels blocked, default deadline: the firmware ends the blocked segment
    with TIMEOUT instead of finishing on its clock, the goal ends `timeout`, the
    robot has not moved, and it drives again once the wheels are free."""
    robot.sim.stall("both", True)
    a = robot.truth()
    t0 = time.monotonic()
    gh, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=0.5, cruise=0.2))
    status, res = robot.result(gh, 40)
    assert res.reason == TIMEOUT and status == STATUS_ABORTED, res
    assert time.monotonic() - t0 < 30
    assert abs(rel(a, robot.truth())[0]) < 0.01
    robot.sim.faults_clear()
    time.sleep(1.0)
    status, res, _ = run_move(robot, token, distance=0.2, cruise=0.2)
    assert res.reason == DONE


def test_push_is_reported_as_a_bump(robot):
    bump = robot.sub(Bump, "/romi/bump", qos=10)
    time.sleep(2.5)                                 # the baseline slow frame has passed
    n0 = len(bump.msgs)
    a = robot.truth()
    robot.sim.push(vx=0.4)                          # a shove the wheels did not cause
    wait_for(lambda: len(bump.msgs) > n0, 8, "a bump message (from the 1 Hz slow frame)")
    assert bump.msgs[-1].kind in (Bump.KIND_IMPACT, Bump.KIND_SKID) and bump.msgs[-1].peak != 0
    assert rel(a, robot.settle())[0] > 0.02         # the push really moved the robot (ground truth)
