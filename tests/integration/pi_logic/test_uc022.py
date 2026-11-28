"""UC-022: the robot stops by itself when the Pi goes quiet (SUC-008).

The "Pi" is killed by stopping the link client abruptly: it closes the ports
and sends nothing more (no STOP). The firmware must bring the robot to rest
from its own jog expiry or from the queue running dry.

Sim parameters: default plant. Tolerances: the robot must be truly at rest
(|v| < 4 mm/s for 0.5 s) within 5 s of the kill and must not have travelled
more than the commanded motion plus a deceleration allowance.
"""
import pytest

from romi_planner.api import MoveV, MoveX
from romi_proto import messages as m

from pi_logic_rig import wait_truth_rest

MM = 1000.0


def test_kill_the_client_mid_jog_robot_stops_at_jog_expiry(rig):
    sim = rig.sim
    t0 = sim.state()
    rig.submit(MoveV(v_x_mm_s=200, omega_rad_s=0, duration_ms=1200))
    rig.wait_for(lambda: rig.latest.ref_l > 150, what="jog running")
    rig.stop()                                      # the client dies: no STOP sent
    end = wait_truth_rest(sim, timeout=8)
    travelled = (end["x"] - t0["x"]) * MM
    # It ran until the jog expired (1.2 s at 200 mm/s) and no longer.
    assert 80 < travelled < 200 * 1.2 + 40


def test_kill_the_client_mid_chain_queue_runs_dry_and_ramps_to_zero(rig):
    """Accelerate and cruise segments are queued but no decelerate segment ever
    arrives, like a client that dies half-way through a path."""
    sim = rig.sim
    t0 = sim.state()
    # 0 -> 200 mm/s over 20 mm per wheel (s = 40 -> 400 in 0.1 mm), then cruise
    # 400 mm per wheel (s = 800 mm = 8000 units). advisory times: 200 ms, 2 s.
    assert rig.link.send_seg(m.Seg(200, 200, 400, 200, 0)).result(5).status == m.Status.OK
    assert rig.link.send_seg(m.Seg(200, 200, 8000, 2000, 0)).result(5).status == m.Status.OK
    rig.wait_for(lambda: rig.latest.vel_l > 150, what="cruising")
    rig.stop()                                      # killed mid-chain
    end = wait_truth_rest(sim, timeout=10)
    travelled = (end["x"] - t0["x"]) * MM
    # The cruise segment runs to its end (the kill does not cancel it), then the
    # empty queue at 200 mm/s ramps to zero over another ~20 mm: 20 + 400 + 20.
    # 40 mm tolerance for ramp lag and the hold swing-back.
    assert travelled == pytest.approx(440, abs=40)
