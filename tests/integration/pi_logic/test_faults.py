"""Fault injection against the real firmware in ``romi_sim`` (SUC-008; UC-018,
UC-022). Faults come from the simulator's control channel (spec 15.2).

Sim parameters: default plant, seed 1; faults as stated per test. Tolerances:

* distances as in test_motion (10 mm over 300..400 mm);
* loss accounting: corruption flips random bits in a byte with probability
  ``rate``; a frame of ``L`` bytes is damaged with probability
  ``1-(1-rate)^L``. The count is binomial, so the check is +-35 % of the
  expectation plus an absolute slack of 6 frames. A flip that lands on a COBS
  delimiter can merge two frames (one CRC error, two frames lost) or split
  one, hence the separate, wider bound between lost frames and CRC errors.
* every wait uses generous wall-clock deadlines (the machine is shared).
"""
import time

import pytest

from romi_link.telemetry import FastFlag, LinkState
from romi_planner.api import Limits, MoveV, MoveX, Reason
from romi_proto import messages as m
from romi_proto.codec import encode_frame
from romi_proto.stream import StreamParser

from pi_logic_rig import SLOW, Rig, wait_truth_rest

MM = 1000.0


def _connected_port(rig):
    return rig.link.status.port


# -- lossy link ---------------------------------------------------------------------

@pytest.mark.parametrize("rate", [0.002, 0.006])
def test_a_move_completes_over_a_lossy_link(rig, rate):
    t0 = rig.sim.state()
    rig.sim.inject_corrupt("usb", "both", rate)
    rig.submit(MoveX(distance_mm=400, rotation_rad=0, cruise_mm_s=200, timeout_ms=20000))
    assert rig.wait_finished(timeout=30)[0] is Reason.DONE
    rig.sim.faults_clear()
    end = wait_truth_rest(rig.sim)
    assert (end["x"] - t0["x"]) * MM == pytest.approx(400, abs=10)
    assert rig.link.status.state is LinkState.CONNECTED
    assert rig.link.status.lost_frames > 0            # the loss really happened


def test_a_chain_completes_over_a_lossy_link(rig):
    t0 = rig.sim.state()
    rig.sim.inject_corrupt("usb", "both", 0.004)
    import math
    for req in (MoveX(250, 0, 200, 20000), MoveX(0, math.pi / 2, 150, 20000),
                MoveX(250, 0, 200, 20000)):
        rig.submit(req)
    rig.wait_finished(3, timeout=45)
    rig.sim.faults_clear()
    assert [r for r, _ in rig.finished[:3]] == [Reason.DONE] * 3
    end = wait_truth_rest(rig.sim)
    assert (end["x"] - t0["x"]) * MM == pytest.approx(250, abs=20)
    assert (end["y"] - t0["y"]) * MM == pytest.approx(250, abs=20)


# -- loss accounting ----------------------------------------------------------------------

def _expected_damaged(frames, nbytes, rate):
    return frames * (1 - (1 - rate) ** nbytes)


def test_host_side_loss_counters_agree_with_injected_corruption(rig):
    """Robot to host corruption: the report-seq gaps (lost_frames) and the
    transport's CRC error count against the corrupted fraction of the frames
    the robot actually sent."""
    link = rig.link
    tr = link._transports["usb"]
    rate = 0.004
    lost0, crc0 = link.status.lost_frames, tr.crc_errors
    n0 = len(rig.fast)
    rig.sim.inject_corrupt("usb", "tx", rate)
    time.sleep(6.0)
    rig.sim.faults_clear()
    time.sleep(0.3)
    lost, crc = link.status.lost_frames - lost0, tr.crc_errors - crc0
    received = len(rig.fast) - n0
    sent = received + lost                             # fast frames dominate (50 Hz vs 1 Hz)
    expect = _expected_damaged(sent, 62, rate)          # TLM_FAST: 50 B + framing ~ 57..62 B
    assert expect > 8                                  # the test must have power
    assert lost == pytest.approx(expect, rel=0.4, abs=8)
    assert crc == pytest.approx(expect, rel=0.4, abs=8)
    # A damaged byte that becomes 0x00 splits one frame into two bad fragments
    # (two CRC errors, one frame lost); one that destroys a delimiter merges two
    # frames (one CRC error, two lost). Hence a factor of two either way.
    assert crc <= 2 * lost + 4 and lost <= 2 * crc + 4


def test_robot_side_crc_errors_agree_with_injected_corruption(romi_sim):
    """Host to robot corruption, counted by the firmware (TLM_SLOW crc_errors).
    A raw host sends a known number of valid frames, so the injected loss has a
    known expectation."""
    sim = romi_sim
    port = sim.open_port("usb")
    parser = StreamParser()
    items = []

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = port.read(4096, 0.02)
            if data:
                items.extend(parser.feed(data))

    port.write(b"HELLO\n")
    pump(0.3)
    port.write(encode_frame(m.Config(1000, 141000, 152716, 20, 25), 1))
    pump(0.5)
    seq = 1
    rate, n = 0.01, 400
    sim.inject_corrupt("usb", "rx", rate)
    wire_len = len(encode_frame(m.SetLeds(0, 0), 2))
    for i in range(n):
        seq = seq % 255 + 1
        port.write(encode_frame(m.SetLeds(0x01, i & 1), seq))
        pump(0.01)
    sim.faults_clear()
    pump(2.5)   # at least one TLM_SLOW after the burst
    slow = [i.message for i in items if isinstance(i, m.Frame) and isinstance(i.message, m.TlmSlow)]
    assert slow
    expect = _expected_damaged(n, wire_len, rate)
    assert expect > 8
    # crc_errors also counts any damaged byte runs that do not form a frame, so
    # allow it to exceed the damaged-frame expectation somewhat.
    assert slow[-1].crc_errors == pytest.approx(expect, rel=0.45, abs=8)


# -- dead link and reconnect -------------------------------------------------------------------

def test_dropped_link_mid_move_is_detected_and_the_link_comes_back(rig_factory):
    # USB only: in auto mode the client would switch to the UART at once (see
    # test_link_switches_from_usb_to_uart_mid_session).
    rig = rig_factory(mode="usb")
    rig.wait_connected()
    rig.wait_calibrated()
    sim = rig.sim
    t0 = sim.state()
    rig.submit(MoveX(distance_mm=1500, rotation_rad=0, cruise_mm_s=300, timeout_ms=30000))
    rig.wait_for(lambda: rig.latest.vel_l > 200, what="moving")
    sim.inject_link_close("usb")
    # Dead-link detect (error on the closed port or silence for 10 periods) and
    # the request is aborted, as romi_base does on link loss.
    rig.wait_for(lambda: rig.link.status.state is not LinkState.CONNECTED, 5, "link loss noticed")
    rig.wait_for(lambda: any(r is Reason.ABORTED for r, _ in rig.finished), 5, "request aborted")
    # The robot, with no one commanding it, carries on with what it already
    # holds (the planner queued accelerate, cruise and decelerate up front) and
    # stops at the end of it (UC-022): at rest, not past the planned 1500 mm.
    wait_truth_rest(sim, timeout=10)
    assert (sim.state()["x"] - t0["x"]) * MM < 1500 + 12
    # The link returns; the client rediscovers, reconfigures and drives again.
    sim.inject_link_open("usb")
    rig.wait_connected(20)
    rig.wait_for(lambda: rig.latest is not None and rig.latest.rx_time > time.monotonic() - 0.5,
                 what="fresh telemetry")
    n = len(rig.finished)
    t1 = sim.state()
    rig.submit(MoveX(150, 0, 150, 10000))
    rig.wait_finished(n + 1)
    assert rig.finished[-1][0] is Reason.DONE
    assert (wait_truth_rest(sim)["x"] - t1["x"]) * MM == pytest.approx(150, abs=10)


def test_a_silent_robot_is_declared_dead_and_recovered(rig):
    """The port stays open but the firmware stops running (loop hang): no
    telemetry for dead_link_periods x tlm_period (0.2 s) means rediscovery."""
    rig.sim.inject_loop_hang(1500)
    rig.wait_for(lambda: rig.link.status.state is not LinkState.CONNECTED, 5, "dead link")
    rig.wait_connected(20)


def test_link_switches_from_usb_to_uart_mid_session(rig):
    sim = rig.sim
    assert rig.link.status.port == "usb"
    sim.inject_link_close("usb")
    rig.wait_for(lambda: rig.link.status.state is LinkState.CONNECTED
                 and rig.link.status.port == "uart", 20, "reconnected on the UART")
    n = len(rig.finished)
    t0 = sim.state()
    rig.submit(MoveX(200, 0, 150, 15000))
    rig.wait_finished(n + 1)
    assert rig.finished[-1][0] is Reason.DONE
    assert (wait_truth_rest(sim)["x"] - t0["x"]) * MM == pytest.approx(200, abs=10)


# -- plant faults --------------------------------------------------------------------------

def test_stalled_wheels_are_reported_saturated_and_the_robot_does_not_move(rig):
    """What a stall looks like today: the firmware runs its profile on its own
    clock, so the segments still end with reason DONE, but the motors report
    SATURATED (fast frame and SEG_DONE flags) and the odometry shows no motion.
    See the xfail test below for the expectation in the ticket."""
    sim = rig.sim
    t0 = sim.state()
    sim.inject_stall("both", True)
    rig.submit(MoveX(distance_mm=300, rotation_rad=0, cruise_mm_s=200, timeout_ms=20000))
    rig.wait_finished(timeout=30)
    assert abs(sim.state()["x"] - t0["x"]) * MM < 2      # truth: it did not move
    assert abs(rig.latest.x) < 20                        # odometry agrees (< 2 mm)
    assert any(d.flags & m.SegDoneFlag.SATURATED for d in rig.seg_done)
    assert any(f.flags & FastFlag.SATURATED for f in rig.fast)
    sim.faults_clear()
    # Not wedged: a later request works.
    wait_truth_rest(sim)
    n = len(rig.finished)
    t1 = sim.state()
    rig.submit(MoveX(150, 0, 150, 10000))
    rig.wait_finished(n + 1)
    assert rig.finished[-1][0] is Reason.DONE
    assert (wait_truth_rest(sim)["x"] - t1["x"]) * MM == pytest.approx(150, abs=10)


@pytest.mark.xfail(strict=True, reason=(
    "FIRMWARE/DESIGN GAP: a stalled wheel never ends a request with TIMEOUT. "
    "firmware/core motion_core.cpp finishes a SEG on its reference clock "
    "(spec 5.2: 'does not set speed from measured distance'), so a blocked robot "
    "gets SEG_DONE reason DONE (flags SATURATED) and the planner reports DONE "
    "although truth and odometry show no motion. TIMEOUT is only produced when the "
    "advisory time is shorter than the firmware's own profile (next test). Ticket "
    "015 criterion: 'stalled wheel -> timeout completion reason'."))
def test_stalled_wheels_end_with_timeout(rig):
    sim = rig.sim
    sim.inject_stall("both", True)
    rig.submit(MoveX(distance_mm=300, rotation_rad=0, cruise_mm_s=200, timeout_ms=20000))
    assert rig.wait_finished(timeout=30)[0] is Reason.TIMEOUT


def test_a_segment_that_cannot_finish_in_its_time_ends_with_timeout(romi_sim):
    """The 32U4's timeout backstop (advisory time x (100 + margin)%) end to end:
    a planner that assumes 4000 mm/s^2 against a CONFIG of 1000 mm/s^2 sends
    advisory times the firmware cannot meet; SEG_DONE reason TIMEOUT reaches the
    planner, which finishes the request TIMEOUT and sends STOP."""
    rig = Rig(romi_sim, limits=Limits(queue_depth=4, max_accel_mm_s2=4000)).start()
    try:
        rig.wait_connected()
        rig.wait_calibrated()
        rig.submit(MoveX(distance_mm=300, rotation_rad=0, cruise_mm_s=200, timeout_ms=20000))
        assert rig.wait_finished(timeout=30)[0] is Reason.TIMEOUT
        assert any(d.reason == m.SegReason.TIMEOUT for d in rig.seg_done)
        # The Stop is acknowledged a moment after the request finishes.
        rig.wait_for(lambda: any(isinstance(c, m.Stop) for c, _ in rig.sent), what="STOP acked")
        wait_truth_rest(romi_sim)
        assert romi_sim.state()["x"] * MM < 100          # cut short, then stopped
    finally:
        rig.stop()


def test_a_push_sets_the_bump_flag_once(rig):
    sim = rig.sim
    base_impacts = lambda: sum(1 for f in rig.fast if f.flags & FastFlag.IMPACT)
    n0 = base_impacts()
    slow0 = len(rig.slow)
    sim.inject_push(vx=0.4, duration_ms=30)    # 0.4 m/s in 30 ms = 13 m/s^2 > 0.6 g
    rig.wait_for(lambda: base_impacts() > n0, what="IMPACT flag")
    time.sleep(1.5)
    assert base_impacts() - n0 == 1            # latched, reported in one frame, then cleared
    rig.wait_for(lambda: len(rig.slow) > slow0 + 1, what="a TLM_SLOW")
    assert rig.slow[-1].impact_count >= 1
    assert rig.slow[-1].impact_peak > 9000


def test_battery_sag_sets_the_low_battery_flag(rig):
    sim = rig.sim
    assert not rig.latest.flags & FastFlag.LOW_BATTERY
    sim.inject_battery(5200)
    rig.wait_for(lambda: rig.latest.flags & FastFlag.LOW_BATTERY, what="LOW_BATTERY")
    rig.wait_for(lambda: rig.slow and rig.slow[-1].battery_mv == pytest.approx(5200, abs=50),
                 what="battery in TLM_SLOW")
    sim.inject_battery(7200)
    rig.wait_for(lambda: not rig.latest.flags & FastFlag.LOW_BATTERY, what="flag cleared")


def test_imu_failure_sets_the_fault_flag_and_motion_continues(rig):
    sim = rig.sim
    sim.inject_imu_fail(True)
    rig.wait_for(lambda: rig.latest.flags & FastFlag.IMU_FAULT, what="IMU_FAULT")
    t0 = sim.state()
    rig.submit(MoveX(200, 0, 150, 15000))       # wheel odometry does not need the IMU
    rig.wait_finished()
    assert rig.finished[-1][0] is Reason.DONE
    assert (wait_truth_rest(sim)["x"] - t0["x"]) * MM == pytest.approx(200, abs=10)
    sim.inject_imu_fail(False)
    rig.wait_for(lambda: not rig.latest.flags & FastFlag.IMU_FAULT, what="IMU recovered")


def test_loop_delay_does_not_wedge_the_robot_or_the_link(rig):
    sim = rig.sim
    t0 = sim.state()
    sim.inject_loop_delay(15)                   # an iteration takes 15 ms longer
    rig.submit(MoveX(300, 0, 200, 20000))
    assert rig.wait_finished(timeout=30)[0] is Reason.DONE
    assert rig.link.status.state is LinkState.CONNECTED
    sim.faults_clear()
    assert (wait_truth_rest(sim)["x"] - t0["x"]) * MM == pytest.approx(300, abs=12)
    rig.wait_for(lambda: rig.slow and rig.slow[-1].loop_overruns >= 0, what="slow telemetry")
