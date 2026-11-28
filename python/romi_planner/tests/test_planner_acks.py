"""Ack-aware resync: a segment waiting for its ACK is not a finished one.

Under byte corruption the link client resends a SEG until it is acknowledged,
so the 32U4 queue (telemetry) legitimately lags what the planner has sent.
Lost SEG_DONE reports, with or without the client's inferred report, must
still never finish a goal early nor make it count a segment twice.
"""
import pytest

from planner_robot_model import IdealRobot, run_lossy_link
from romi_planner.api import Limits, MoveX, Reason
from romi_planner.planner import create_planner

LIM = Limits()


def travel(robot):
    return (robot.dist[0] + robot.dist[1]) / 2.0


@pytest.mark.parametrize("latency,ack_delay", [
    (0, 0), (3, 0), (8, 0), (0, 8), (5, 10), (7, 7), (12, 0)])
def test_unacked_segments_are_never_taken_for_finished(latency, ack_delay):
    planner, robot = create_planner(LIM), IdealRobot(LIM)
    planner.submit(MoveX(distance_mm=1200, rotation_rad=0, cruise_mm_s=400, timeout_ms=60000))
    reason, msg, robot = run_lossy_link(planner, robot, latency=latency, ack_delay=ack_delay)
    assert reason is Reason.DONE, msg
    assert travel(robot) == pytest.approx(1200, abs=2.0)


@pytest.mark.parametrize("infer_after", [None, 3, 8])
@pytest.mark.parametrize("latency,ack_delay", [(0, 0), (4, 6)])
@pytest.mark.parametrize("drop", [{0}, {1}, {2}, {0, 1, 2}])
def test_lost_seg_done_does_not_finish_early_or_twice(drop, latency, ack_delay, infer_after):
    planner, robot = create_planner(LIM), IdealRobot(LIM)
    planner.submit(MoveX(distance_mm=1200, rotation_rad=0, cruise_mm_s=400, timeout_ms=60000))
    reason, msg, robot = run_lossy_link(
        planner, robot, latency=latency, ack_delay=ack_delay, drop_done=drop,
        infer_after=infer_after)
    assert reason is Reason.DONE, msg
    assert travel(robot) == pytest.approx(1200, abs=2.0)


def test_on_acked_for_unknown_command_is_ignored():
    from romi_proto.messages import Seg
    planner = create_planner(LIM)
    planner.on_acked(Seg(vl=1, vr=1, s=10, time=100, flags=0))
