"""The real planner and link client drive the real firmware in ``romi_sim``,
judged against the simulator's ground truth (SUC-003; UC-001..UC-008).

Sim parameters: default plant (seed 1, ~70 mm wheels, 141 mm track, motor lag,
gyro noise), CONFIG from ``LinkConfig`` defaults (accel 1000 mm/s^2), planner
``Limits(queue_depth=4)`` (the firmware queue holds 4 segments including the
one in progress).

Tolerances (ground truth, not odometry) and why:

* straight / arc distance: 10 mm over 300..500 mm. The firmware completes a
  segment on encoder distance, so the truth error is encoder quantisation
  (0.15 mm), motor lag and the hold swing-back after the stop; measured
  errors are a few mm.
* heading: 0.05 rad (~3 deg). Odometry is encoder-based, the plant's wheel
  base and the CONFIG track width agree, so the error is lag and the hold.
* position of a pivot: 10 mm drift.
* go_to arrival: the planner finishes when the ODOMETRY pose is within
  ``arrive_mm``; truth must be within arrive_mm + 25 mm (stopping distance
  and odometry/truth disagreement).
* jog distance: v*T within 35 mm (the robot ramps up and down at 1000 mm/s^2,
  which cancels to first order, and the firmware's expiry timer starts when
  the jog is received, not when the planner decided).
"""
import math

import pytest

from romi_link.telemetry import FastFlag
from romi_planner.api import (EStop, GoToR, GoToW, MoveV, MoveX, Reason, Stop,
                              WheelsV, WheelsX)
from romi_proto import messages as m

from pi_logic_rig import SLOW, wait_truth_rest

MM = 1000.0


def settle(rig):
    rig.wait_idle()
    return wait_truth_rest(rig.sim)


def delta(before, after):
    return after["x"] - before["x"], after["y"] - before["y"], after["yaw"] - before["yaw"]


# -- jogs ---------------------------------------------------------------------------

def test_move_v_runs_for_its_duration_then_stops_by_itself(rig):
    t0 = rig.sim.state()
    rig.submit(MoveV(v_x_mm_s=150, omega_rad_s=0, duration_ms=800))
    assert rig.wait_finished()[0] is Reason.DONE
    end = settle(rig)
    dx, dy, dyaw = delta(t0, end)
    assert dx * MM == pytest.approx(150 * 0.8, abs=35)
    assert abs(dy) < 0.01 and abs(dyaw) < 0.05
    assert not rig.latest.flags & FastFlag.JOG_ACTIVE


def test_move_v_with_yaw_rate(rig):
    t0 = rig.sim.state()
    rig.submit(MoveV(v_x_mm_s=0, omega_rad_s=1.0, duration_ms=1000))
    assert rig.wait_finished()[0] is Reason.DONE
    dx, dy, dyaw = delta(t0, settle(rig))
    assert dyaw == pytest.approx(1.0, abs=0.12)   # ramp up/down + start latency
    assert math.hypot(dx, dy) * MM < 15


def test_wheels_v_with_expiry(rig):
    t0 = rig.sim.state()
    rig.submit(WheelsV(left_mm_s=100, right_mm_s=200, duration_ms=1000))
    assert rig.wait_finished()[0] is Reason.DONE
    dx, dy, dyaw = delta(t0, settle(rig))
    # Differential drive: yaw = (dR - dL)/track = (200-100) mm/s * 1 s / 141 mm.
    assert dyaw == pytest.approx(0.1 * 1.0 / 0.141, abs=0.12)
    assert math.hypot(dx, dy) * MM == pytest.approx(150, abs=40)


def test_a_new_jog_replaces_the_old_one(rig):
    rig.submit(MoveV(v_x_mm_s=150, omega_rad_s=0, duration_ms=5000))
    rig.wait_for(lambda: rig.latest.ref_l > 100, what="jog running")
    rig.submit(MoveV(v_x_mm_s=-100, omega_rad_s=0, duration_ms=500))
    rig.wait_finished(2)
    assert [r for r, _ in rig.finished[:2]] == [Reason.ABORTED, Reason.DONE]
    settle(rig)


# -- profiled moves -----------------------------------------------------------------

@pytest.mark.parametrize("distance", [300, 500, -250])
def test_move_x_straight(rig, distance):
    t0 = rig.sim.state()
    rig.submit(MoveX(distance_mm=distance, rotation_rad=0, cruise_mm_s=200, timeout_ms=15000))
    assert rig.wait_finished()[0] is Reason.DONE
    dx, dy, dyaw = delta(t0, settle(rig))
    assert dx * MM == pytest.approx(distance, abs=10)
    assert abs(dy) * MM < 8 and abs(dyaw) < 0.03


def test_move_x_arc(rig):
    t0 = rig.sim.state()
    d, theta = 400.0, 1.0       # centre-line length 400 mm, turning 1 rad CCW
    rig.submit(MoveX(distance_mm=d, rotation_rad=theta, cruise_mm_s=200, timeout_ms=15000))
    assert rig.wait_finished()[0] is Reason.DONE
    dx, dy, dyaw = delta(t0, settle(rig))
    r = d / theta
    assert dyaw == pytest.approx(theta, abs=0.05)
    assert dx * MM == pytest.approx(r * math.sin(theta), abs=12)
    assert dy * MM == pytest.approx(r * (1 - math.cos(theta)), abs=12)


def test_move_x_pivot_in_place(rig):
    t0 = rig.sim.state()
    rig.submit(MoveX(distance_mm=0, rotation_rad=math.pi / 2, cruise_mm_s=150, timeout_ms=15000))
    assert rig.wait_finished()[0] is Reason.DONE
    dx, dy, dyaw = delta(t0, settle(rig))
    assert dyaw == pytest.approx(math.pi / 2, abs=0.05)
    assert math.hypot(dx, dy) * MM < 10


def test_wheels_x(rig):
    t0 = rig.sim.state()
    rig.submit(WheelsX(left_mm=200, right_mm=300, cruise_mm_s=200, timeout_ms=15000))
    assert rig.wait_finished()[0] is Reason.DONE
    dx, dy, dyaw = delta(t0, settle(rig))
    assert dyaw == pytest.approx(100 / 141.0, abs=0.05)
    assert math.hypot(dx, dy) * MM == pytest.approx(250, abs=12)


def test_chained_path_square_corner(rig):
    """Forward, turn left 90 degrees, forward: three chained requests (they end
    at rest between each other, a known planner gap tracked separately)."""
    t0 = rig.sim.state()
    for req in (MoveX(300, 0, 200, 15000), MoveX(0, math.pi / 2, 150, 15000),
                MoveX(300, 0, 200, 15000)):
        rig.submit(req)
    rig.wait_finished(3, timeout=30)
    assert [r for r, _ in rig.finished[:3]] == [Reason.DONE] * 3
    dx, dy, dyaw = delta(t0, settle(rig))
    assert dx * MM == pytest.approx(300, abs=15)
    assert dy * MM == pytest.approx(300, abs=15)
    assert dyaw == pytest.approx(math.pi / 2, abs=0.06)


def test_replace_a_running_move(rig):
    rig.submit(MoveX(distance_mm=1500, rotation_rad=0, cruise_mm_s=250, timeout_ms=30000))
    rig.wait_for(lambda: rig.latest.vel_l > 150, what="first move at speed")
    at_replace = rig.sim.state()
    rig.submit(MoveX(distance_mm=-100, rotation_rad=0, cruise_mm_s=150, timeout_ms=15000,
                     replace=True))
    rig.wait_finished(2, timeout=30)
    assert [r for r, _ in rig.finished[:2]] == [Reason.ABORTED, Reason.DONE]
    end = settle(rig)
    # The replacement is planned from the current velocity and its distance is
    # measured from the point of replacement (the part of the first move that
    # already ran is not undone). 60 mm tolerance: the truth sample at the
    # moment of submit is up to ~one planner round trip (~40 ms at 250 mm/s =
    # 10 mm) stale, plus the reversal through zero.
    assert (end["x"] - at_replace["x"]) * MM == pytest.approx(-100, abs=60)
    assert end["x"] < 0.9


# -- go_to ----------------------------------------------------------------------------

def test_go_to_w_arrives(rig):
    rig.submit(GoToW(x_mm=400, y_mm=200, speed_mm_s=200, arrive_mm=20, timeout_ms=30000))
    assert rig.wait_finished(timeout=30)[0] is Reason.DONE
    end = settle(rig)
    assert math.hypot(end["x"] * MM - 400, end["y"] * MM - 200) < 20 + 25


def test_go_to_r_arrives(rig):
    t0 = rig.sim.state()
    # Robot frame: 300 mm ahead, 100 mm to the right. Start pose is (0,0,0).
    rig.submit(GoToR(x_mm=300, y_mm=-100, speed_mm_s=200, arrive_mm=20, timeout_ms=30000))
    assert rig.wait_finished(timeout=30)[0] is Reason.DONE
    end = settle(rig)
    assert math.hypot((end["x"] - t0["x"]) * MM - 300, (end["y"] - t0["y"]) * MM + 100) < 45


def test_go_to_w_behind_the_robot_pivots_first(rig):
    rig.submit(GoToW(x_mm=-200, y_mm=0, speed_mm_s=150, arrive_mm=20, timeout_ms=30000))
    assert rig.wait_finished(timeout=30)[0] is Reason.DONE
    end = settle(rig)
    assert math.hypot(end["x"] * MM + 200, end["y"] * MM) < 45


# -- stop and estop ---------------------------------------------------------------------

def test_stop_ramps_to_zero_and_finishes_the_request(rig):
    t0 = rig.sim.state()
    rig.submit(MoveX(distance_mm=2000, rotation_rad=0, cruise_mm_s=300, timeout_ms=30000))
    rig.wait_for(lambda: rig.latest.vel_l > 200, what="move at speed")
    rig.submit(Stop())
    assert rig.wait_finished()[0] is Reason.STOP
    end = settle(rig)
    assert 0.05 < end["x"] - t0["x"] < 0.9     # stopped well short of 2 m
    assert not rig.planner.busy
    # Not latched: a new move works.
    n = len(rig.finished)
    rig.submit(MoveX(100, 0, 150, 10000))
    rig.wait_finished(n + 1)
    assert rig.finished[-1][0] is Reason.DONE


def test_estop_latches_refuses_motion_and_clears(rig):
    t0 = rig.sim.state()
    rig.submit(MoveX(distance_mm=2000, rotation_rad=0, cruise_mm_s=300, timeout_ms=30000))
    rig.wait_for(lambda: rig.latest.vel_l > 200, what="move at speed")
    rig.submit(EStop())
    assert rig.wait_finished()[0] is Reason.ESTOP
    rig.wait_for(lambda: rig.latest.flags & FastFlag.ESTOP_LATCHED, what="latched flag")
    wait_truth_rest(rig.sim)
    # While latched the robot refuses motion.
    ack = rig.link.send_seg(m.Seg(100, 100, 600, 300, 0)).result(SLOW)
    assert ack.status == m.Status.ESTOPPED
    # Clear, and drive again.
    assert rig.link.send_estop_clear().result(SLOW).status == m.Status.OK
    rig.wait_for(lambda: not rig.latest.flags & FastFlag.ESTOP_LATCHED, what="latch cleared")
    n = len(rig.finished)
    t1 = rig.sim.state()
    rig.submit(MoveX(150, 0, 150, 10000))
    rig.wait_finished(n + 1)
    assert rig.finished[-1][0] is Reason.DONE
    assert (settle(rig)["x"] - t1["x"]) * MM == pytest.approx(150, abs=10)
