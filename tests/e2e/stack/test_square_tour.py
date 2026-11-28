"""The square tour (see tests/e2e/square_tour/tour.py): a 500 mm straight trapezoid
and a 400 mm square through /romi/move goals, judged against ground truth. The same
code runs standalone as scripts/square-tour.sh; this test asserts the ticket's bounds
and leaves the CSV and chart files under build/e2e/square-tour/."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "square_tour"))
import tour  # noqa: E402


@pytest.fixture(scope="module")
def recorder(_stack):
    rec = tour.Recorder(_stack)
    yield rec
    rec.close()


def test_straight_trapezoid_500_mm(robot, recorder):
    r = tour.run_straight(robot, recorder)
    assert r["reasons"] == [tour.DONE] and r["statuses"] == [tour.STATUS_SUCCEEDED]
    assert r["telemetry_frames_lost"] == 0
    assert r["forward_m"] == pytest.approx(0.5, abs=0.010)        # ticket bound: 10 mm
    assert abs(r["lateral_m"]) < 0.008                              # ticket bound: 8 mm
    # Rest -> cruise -> rest: the commanded reference peaks at the 200 mm/s cruise.
    assert r["peak_commanded_m_s"] == pytest.approx(0.2, abs=0.01)
    assert r["telemetry_samples"] > 100 and os.path.exists(r["csv"]) and os.path.exists(r["chart"])
    # Recorded, not hidden (untuned gains): the measured speed overshoots the command.
    print("straight: peak measured %.0f mm/s, lowest %.0f mm/s" % (
        r["peak_measured_m_s"] * 1000, r["lowest_measured_m_s"] * 1000))


def test_square_400_mm_sides(robot, recorder):
    r = tour.run_square(robot, recorder)
    assert r["reasons"] == [tour.DONE] * 8 and r["statuses"] == [tour.STATUS_SUCCEEDED] * 8
    assert r["telemetry_frames_lost"] == 0
    assert r["return_error_m"] < 0.015                              # ticket bound: 15 mm
    import math
    assert abs(math.degrees(r["yaw_turned_rad"]) - 360.0) < 3.0     # ticket bound: 3 degrees
    assert os.path.exists(r["csv"]) and os.path.exists(r["chart"])
