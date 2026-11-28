"""Fault runs through the real pty link: corrupted bytes, link drop mid-move
(node reconnects, status reflects it), stalled wheel (timeout result)."""
import time

import pytest
from romi_interfaces.action import Move
from romi_interfaces.msg import RomiStatus

from rig import stream, reached, ABORTED, DONE, STATUS_ABORTED, TIMEOUT, move_goal, wait_for


@pytest.fixture
def claimed(robot):
    robot.token = robot.keep_claim("alice", lease=3.0)
    return robot


def test_corrupted_link_still_gets_there(claimed):
    """Random bit flips in both directions (0.1% of the bytes; about one 50-byte
    telemetry frame in twenty is damaged, plus the odd command or ack): the codec's
    checksums reject bad frames, commands are resent until acknowledged, so the
    moves still complete as asked, and the status counts the lost telemetry."""
    r = claimed
    r.sim.inject_corrupt("usb", "both", 0.001)
    a = r.truth()
    for _ in range(3):
        gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.3, cruise=0.2))
        status, res = r.result(gh, 60)
        assert res.reason == DONE, (res, r.node_log()[-2000:])
    end = r.settle()
    r.sim.faults_clear()
    assert end["x"] - a["x"] == pytest.approx(0.9, abs=0.05)
    assert r.status.last.link == RomiStatus.LINK_CONNECTED
    wait_for(lambda: r.status.last.lost_frames > 0, 10, "status.lost_frames to count")


@pytest.mark.xfail(strict=False, reason=(
    "DEFECT (python/romi_planner, planner.py _resync / spec 14 acks): under heavier "
    "corruption (0.3% of bytes) a SEG still waiting for its ACK/resend is taken for "
    "one whose SEG_DONE was lost (fast frame queue < in-flight for 3 frames, 60 ms), "
    "so the goal is finished DONE early and the robot travels only part of the "
    "distance; a retransmitted segment can also overrun into a TIMEOUT. Needs the "
    "planner to know which segments the 32U4 has acknowledged. Reported to the team "
    "lead; owned by ticket 015's scope, not fixed here."))
def test_heavily_corrupted_link_moves_exactly(claimed):
    r = claimed
    r.sim.inject_corrupt("usb", "both", 0.003)
    a = r.truth()
    for _ in range(2):
        gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.3, cruise=0.2))
        status, res = r.result(gh, 60)
        assert res.reason == DONE, res
    end = r.settle()
    r.sim.faults_clear()
    assert end["x"] - a["x"] == pytest.approx(0.6, abs=0.04)


def test_corrupted_link_jog_still_drives(claimed):
    """Jogs are a fire-and-forget stream: with 0.5% corruption a cmd_vel stream
    still drives the robot at about the commanded speed."""
    from geometry_msgs.msg import Twist
    r = claimed
    r.sim.inject_corrupt("usb", "both", 0.005)
    for ev in r._renewers:
        ev.set()
    from romi_interfaces.srv import Release
    r.call(Release, "/romi/release", Release.Request(token=r.token))     # cmd_vel needs no claim
    pub = r.pub(Twist, "/romi/cmd_vel")
    a = r.truth()

    def make():
        m = Twist()
        m.linear.x = 0.2
        return m
    smp = stream(r, pub, make, 1.5)
    assert reached(smp, "vl") == pytest.approx(0.2, rel=0.4)
    r.sim.faults_clear()
    assert r.settle()["x"] - a["x"] > 0.15


def test_link_drop_mid_move_then_reconnect(claimed):
    r = claimed
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=1.0, cruise=0.2))
    wait_for(lambda: r.truth()["vl"] > 0.1, 10, "robot moving")
    r.sim.inject_link_close("usb")
    # The node notices, reports it, and finishes the goal as aborted ("link lost").
    wait_for(lambda: r.status.last.link != RomiStatus.LINK_CONNECTED, 10, "status to drop")
    status, res = r.result(gh, 10)
    assert res.reason == ABORTED and status == STATUS_ABORTED
    assert "link" in res.message
    r.sim.inject_link_open("usb")
    # It reconnects by itself and drives again.
    r.wait_connected(timeout=40)
    assert r.status.last.link == RomiStatus.LINK_CONNECTED
    r.settle(timeout=20)
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.1, cruise=0.2))
    assert r.result(gh, 30)[1].reason == DONE


def test_goal_refused_while_the_link_is_down(claimed):
    r = claimed
    r.sim.inject_link_close("usb")
    wait_for(lambda: r.status.last.link != RomiStatus.LINK_CONNECTED, 10, "status to drop")
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.1))
    _, res = r.result(gh, 5)
    assert res.reason == 5 and "not connected" in res.message
    r.sim.inject_link_open("usb")
    r.wait_connected(timeout=40)


def test_stalled_wheel_ends_in_timeout_when_the_deadline_passes(claimed):
    """A blocked wheel never gets the robot anywhere: with the goal's own deadline
    shorter than the profile the goal ends with TIMEOUT, the robot is stopped and
    free to move once the wheel is released."""
    r = claimed
    r.sim.inject_stall("both", True)
    t0 = time.monotonic()
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.5, cruise=0.2, timeout=1.5))
    status, res = r.result(gh, 30)
    assert res.reason == TIMEOUT and status == STATUS_ABORTED, res
    assert time.monotonic() - t0 < 6
    assert abs(r.truth()["x"]) < 0.01
    r.sim.faults_clear()
    time.sleep(1.0)                      # let the stopped robot's ramps end
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.2, cruise=0.2))
    assert r.result(gh, 30)[1].reason == DONE


@pytest.mark.xfail(strict=False, reason=(
    "DEFECT (firmware segments are clocked, spec 5.2/5.4, and the planner ignores the "
    "SEG_DONE SATURATED flag): with a stalled wheel every segment still ends DONE on "
    "its own clock, flags=SATURATED, so the goal succeeds after its nominal time with "
    "distance 0 instead of ending in TIMEOUT. The advisory-time timeout never fires. "
    "Needs firmware or planner policy (use SATURATED / odometry shortfall). Reported "
    "to the team lead."))
def test_stalled_wheel_times_out_with_the_default_deadline(claimed):
    r = claimed
    r.sim.inject_stall("both", True)
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.5, cruise=0.2))
    status, res = r.result(gh, 30)
    assert res.reason == TIMEOUT, res


def test_one_stalled_wheel_makes_the_robot_swing(claimed):
    """Left wheel blocked, right wheel driven: the robot pivots about the left
    wheel (counter-clockwise, positive yaw) until the goal's deadline."""
    r = claimed
    r.sim.inject_stall("left", True)
    gh, _ = r.goal(Move, "/romi/move", move_goal(r.token, distance=0.4, cruise=0.2, timeout=1.5))
    peak = 0.0
    while not gh.result_future.done():
        peak = max(peak, r.truth()["yaw"])
        time.sleep(0.05)
    status, res = r.result(gh)
    assert res.reason == TIMEOUT
    assert peak > 0.3, peak               # ~0.9 rad in 1.5 s on the reference sim
