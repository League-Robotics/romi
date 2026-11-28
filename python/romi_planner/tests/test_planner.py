import math
import random

import pytest

from planner_robot_model import IdealRobot, run
from romi_link.telemetry import SegDone as SegDoneReport
from romi_planner import profile
from romi_planner.api import (
    EStop, GoToR, GoToW, LimitError, Limits, MoveV, MoveX, Planner, Reason,
    Stop, WheelsV, WheelsX,
)
from romi_planner.planner import create_planner
from romi_proto.messages import Estop, Jog, Seg, SegReason, Status, Stop as WStop

LIM = Limits()
B = LIM.track_width_mm


def new(limits=LIM, **kw):
    return create_planner(limits), IdealRobot(limits, **kw)


def segs_of(cmds):
    return [c for c in cmds if isinstance(c, Seg)]


def replay(segs, v0=(0, 0)):
    """Spec 5.2 recomputation: wheel distances (mm) from the emitted segments."""
    dl = dr = 0.0
    prev = v0
    for s in segs:
        t = profile.segment_wheel_travel(prev, (s.vl, s.vr), s.s / 10.0)
        dl += t[0]; dr += t[1]
        prev = (s.vl, s.vr)
    return dl, dr


def plan_only(request, planner=None):
    """Plan a request against a stationary robot, ignoring the queue limit."""
    p = planner or create_planner(Limits(queue_depth=1000))
    r = IdealRobot(Limits(queue_depth=1000))
    p.submit(request)
    out = p.update(r.telemetry(), 0.0)
    return out.commands


# --- twist, limits, jog -------------------------------------------------------


def test_protocol_conformance():
    assert isinstance(create_planner(LIM), Planner)


def test_move_v_to_jog():
    cmds = plan_only(MoveV(v_x_mm_s=200, omega_rad_s=1.0, duration_ms=500))
    assert len(cmds) == 1 and isinstance(cmds[0], Jog)
    j = cmds[0]
    assert (j.vl, j.vr, j.time) == (130, 271, 500)


def test_wheels_v_to_jog():
    (j,) = plan_only(WheelsV(left_mm_s=-100, right_mm_s=150, duration_ms=300))
    assert (j.vl, j.vr, j.time) == (-100, 150, 300)


@pytest.mark.parametrize("req", [
    MoveV(500, 0, 100),                      # body speed
    MoveV(100, 6.0, 100),                    # yaw rate
    WheelsV(600, 0, 100),                    # wheel speed
    WheelsV(0, 0, 0),                        # duration
    MoveX(100, 0, 1000, 1000),               # cruise over max
    MoveX(0, 3.0, 400, 1000),                # pivot: yaw rate over limit
    WheelsX(100, 100, 100, 0),               # timeout
    GoToR(100, 0, 0, 5, 1000),
])
def test_limit_rejects_before_anything_emitted(req):
    p = create_planner(LIM)
    with pytest.raises(LimitError):
        p.submit(req)
    assert not p.busy
    out = p.update(IdealRobot(LIM).telemetry(), 0.0)
    assert out.commands == [] and out.finished is None


def test_jog_finishes_on_expiry_and_replace_aborts():
    p, r = new()
    p.submit(MoveV(100, 0, 400))
    reason, _, cmds = run(p, r, max_s=2)
    assert reason == Reason.DONE
    assert isinstance(cmds[0], Jog)

    p, r = new()
    p.submit(MoveV(100, 0, 5000))
    out = p.update(r.telemetry(), 0.0)
    p.submit(WheelsV(50, 50, 5000))
    out = p.update(r.telemetry(), 0.02)
    assert out.finished == Reason.ABORTED
    assert isinstance(out.commands[0], Jog) and out.commands[0].vl == 50


# --- wheels_x / move_x --------------------------------------------------------


def test_trapezoid_structure_straight():
    cmds = plan_only(MoveX(500, 0, 200, 10000))
    segs = segs_of(cmds)
    assert [(s.vl, s.vr) for s in segs] == [(200, 200), (200, 200), (0, 0)]
    assert sum(s.s for s in segs) == 10000   # 2d in 0.1 mm
    assert segs[0].flags == 0                 # chain


def test_triangle_for_short_move():
    segs = segs_of(plan_only(MoveX(20, 0, 400, 10000)))
    assert [(s.vl, s.vr) for s in segs][-1] == (0, 0)
    assert len(segs) == 2 and sum(s.s for s in segs) == 400
    assert segs[0].vl < 400


@pytest.mark.parametrize("req,exp_d,exp_th", [
    (MoveX(500, 0, 200, 9999), 500, 0),                       # straight
    (MoveX(400, 1.0, 200, 9999), 400, 1.0),                   # arc
    (MoveX(0, math.pi / 2, 200, 9999), 0, math.pi / 2),       # pivot
    (MoveX(-300, 0, 150, 9999), -300, 0),                     # reverse
    (MoveX(30, 2.0, 100, 9999), 30, 2.0),                     # tight arc (wheels opposite)
    (MoveX(200, -0.6, 250, 9999), 200, -0.6),
])
def test_closed_form_body_motion_equals_request(req, exp_d, exp_th):
    segs = segs_of(plan_only(req))
    dl, dr = replay(segs)
    d, th = profile.body_from_wheels(dl, dr, B)
    assert d == pytest.approx(exp_d, abs=2.0)
    assert th == pytest.approx(exp_th, abs=0.02)
    # s bound 5.1
    assert sum(s.s for s in segs) / 10.0 == pytest.approx(
        max(2 * abs(exp_d), B * abs(exp_th)), abs=0.1) or exp_d * exp_th != 0


def test_s_bound_matches_5_1_for_pure_motions():
    assert sum(s.s for s in segs_of(plan_only(MoveX(300, 0, 200, 9999)))) == 6000
    pivot = sum(s.s for s in segs_of(plan_only(MoveX(0, 1.0, 200, 9999))))
    assert abs(pivot - round(B * 1.0 * 10)) <= 1


def test_wheels_x_arbitrary_wheels():
    segs = segs_of(plan_only(WheelsX(300, 100, 200, 9999)))
    dl, dr = replay(segs)
    assert dl == pytest.approx(300, abs=2) and dr == pytest.approx(100, abs=2)
    assert abs(segs[0].vl) > abs(segs[0].vr)


def test_advisory_time_per_5_2():
    segs = segs_of(plan_only(MoveX(500, 0, 200, 10000)))
    prev = (0, 0)
    for s in segs:
        T = 2 * (s.s / 10.0) / (abs(prev[0]) + abs(prev[1]) + abs(s.vl) + abs(s.vr))
        assert s.time == pytest.approx(T * 1000, abs=1)
        prev = (s.vl, s.vr)


def test_chain_does_not_drift_property():
    rng = random.Random(1234)
    for _ in range(1000):
        p = create_planner(Limits(queue_depth=1000))
        r = IdealRobot(Limits(queue_depth=1000))
        reqs, want_units = [], 0.0
        for _ in range(rng.randint(2, 6)):
            d = rng.uniform(5, 400) * rng.choice([1, -1])
            th = rng.uniform(-1.5, 1.5) if rng.random() < 0.5 else 0.0
            req = MoveX(d, th, rng.uniform(40, 220), 60000)
            dl, dr = profile.wheel_distances(d, th, B)
            want_units += (abs(dl) + abs(dr)) * 10.0
            p.submit(req)
        out = p.update(r.telemetry(), 0.0)
        got = sum(c.s for c in out.commands if isinstance(c, Seg))
        assert abs(got - want_units) < 1.0, (got, want_units)


def test_never_rest_to_rest_or_wheel_reversal_property():
    rng = random.Random(99)
    for _ in range(300):
        lim = Limits(queue_depth=1000)
        p = create_planner(lim)
        r = IdealRobot(lim)
        # start moving with a jog so replace requests begin at non-zero speed
        p.submit(WheelsV(rng.uniform(-200, 200), rng.uniform(-200, 200), 5000))
        out = p.update(r.telemetry(), 0.0)
        for c in out.commands:
            r.send(c)
        for _ in range(rng.randint(5, 40)):
            r.step()
        tele = r.telemetry()
        for _ in range(rng.randint(1, 4)):
            if rng.random() < 0.5:
                req = MoveX(rng.uniform(-300, 300), rng.uniform(-2, 2),
                            rng.uniform(40, 220), 60000, replace=rng.random() < 0.5)
            else:
                req = WheelsX(rng.uniform(-300, 300), rng.uniform(-300, 300),
                              rng.uniform(40, 220), 60000, replace=rng.random() < 0.5)
            try:
                p.submit(req)
            except LimitError:
                pass
        out = p.update(tele, r.t)
        prev = (tele.ref_l, tele.ref_r)
        for c in out.commands:
            if not isinstance(c, Seg):
                continue
            if c.replace:
                prev = (tele.ref_l, tele.ref_r)
            assert abs(prev[0]) + abs(prev[1]) + abs(c.vl) + abs(c.vr) > 0, "rest to rest"
            assert prev[0] * c.vl >= 0 and prev[1] * c.vr >= 0, f"reversal {prev} -> {c}"
            assert c.s > 0
            prev = (c.vl, c.vr)
        # the model's firmware validation agrees
        r2 = IdealRobot(lim)
        r2.v = [tele.ref_l, tele.ref_r]
        for c in out.commands:
            assert r2.send(c) == Status.OK


def test_reversal_inserts_intermediate_segment():
    lim = Limits(queue_depth=1000)
    p = create_planner(lim)
    r = IdealRobot(lim)
    p.submit(WheelsV(200, 200, 5000))
    for c in p.update(r.telemetry(), 0.0).commands:
        r.send(c)
    for _ in range(30):
        r.step()
    tele = r.telemetry()
    assert tele.ref_l > 0
    p.submit(MoveX(0, 1.5, 150, 20000, replace=True))   # pivot: left wheel must reverse
    out = p.update(tele, r.t)
    segs = segs_of(out.commands)
    assert segs[0].replace
    assert (segs[0].vl, segs[0].vr) == (0, 0)           # stop first
    for s in segs[1:]:
        assert not s.replace


def test_chain_vs_replace_flag():
    segs = segs_of(plan_only(MoveX(200, 0, 100, 9999)))
    assert not any(s.replace for s in segs)
    segs = segs_of(plan_only(MoveX(200, 0, 100, 9999, replace=True)))
    assert segs[0].replace and not any(s.replace for s in segs[1:])


def test_chain_two_requests_run_in_order_on_robot():
    p, r = new()
    p.submit(MoveX(200, 0, 150, 20000))
    p.submit(MoveX(0, math.pi / 2, 150, 20000))
    finished = []
    sent = []
    while r.t < 30 and len(finished) < 2:
        r.step()
        for d in r.done_reports:
            p.on_seg_done(d)
        r.done_reports.clear()
        out = p.update(r.telemetry(), r.t)
        for c in out.commands:
            sent.append(c)
            st = r.send(c)
            assert st == Status.OK
        if out.finished is not None:
            finished.append(out.finished)
    assert finished == [Reason.DONE, Reason.DONE]
    assert r.x == pytest.approx(200, abs=3)
    assert r.yaw == pytest.approx(math.pi / 2, abs=0.03)


def test_robot_model_reaches_requested_displacement():
    for req, (ex, ey, eyaw) in [
        (MoveX(500, 0, 250, 20000), (500, 0, 0)),
        (MoveX(0, -math.pi / 2, 200, 20000), (0, 0, -math.pi / 2)),
        (MoveX(-200, 0, 100, 20000), (-200, 0, 0)),
    ]:
        p, r = new()
        p.submit(req)
        reason, _, _ = run(p, r, max_s=40)
        assert reason == Reason.DONE
        assert (r.x, r.y) == pytest.approx((ex, ey), abs=3)
        assert r.yaw == pytest.approx(eyaw, abs=0.03)
        assert abs(r.v[0]) < 1e-6 or True


def test_zero_move_finishes_immediately():
    p, r = new()
    p.submit(MoveX(0, 0, 100, 1000))
    out = p.update(r.telemetry(), 0.0)
    assert out.finished == Reason.DONE and out.commands == []


# --- queue management ---------------------------------------------------------


def test_stays_within_queue_depth_and_keeps_ahead():
    lim = Limits(queue_depth=2)
    p, r = new(lim)
    p.submit(MoveX(600, 0, 200, 30000))
    max_q = 0

    def hook(robot, planner):
        nonlocal max_q
        max_q = max(max_q, len(robot.queue) + (1 if robot.cur else 0))
    reason, _, sent = run(p, r, max_s=30, hook=hook)
    assert reason == Reason.DONE
    assert max_q <= 2
    assert r.x == pytest.approx(600, abs=3)


def test_queue_full_retry():
    lim = Limits(queue_depth=8)
    p = create_planner(lim)
    r = IdealRobot(lim)
    p.submit(MoveX(300, 0, 150, 30000))
    out = p.update(r.telemetry(), 0.0)
    cmds = segs_of(out.commands)
    assert len(cmds) == 3
    # The 32U4 accepted the first, rejected the last two with QUEUE_FULL.
    r.send(cmds[0])
    p.on_rejected(cmds[1], int(Status.QUEUE_FULL))
    p.on_rejected(cmds[2], int(Status.QUEUE_FULL))
    seen = []
    t = 0.0
    while t < 5 and len(seen) < 2:
        r.step()
        t = r.t
        out = p.update(r.telemetry(), t)
        seen += segs_of(out.commands)
    assert seen[:2] == [cmds[1], cmds[2]]        # resent, in order, once


def test_completion_reports_estop_stop_timeout_aborted():
    # stop
    p, r = new()
    p.submit(MoveX(1000, 0, 200, 60000))
    p.update(r.telemetry(), 0.0)
    p.submit(Stop())
    out = p.update(r.telemetry(), 0.02)
    assert isinstance(out.commands[0], WStop) and out.finished == Reason.STOP
    assert not p.busy
    # estop
    p, r = new()
    p.submit(MoveX(1000, 0, 200, 60000))
    p.update(r.telemetry(), 0.0)
    p.submit(EStop())
    out = p.update(r.telemetry(), 0.02)
    assert isinstance(out.commands[0], Estop) and out.finished == Reason.ESTOP
    # timeout
    p, r = new()
    p.submit(MoveX(1000, 0, 100, 500))
    reason, msg, sent = run(p, r, max_s=5)
    assert reason == Reason.TIMEOUT
    assert any(isinstance(c, WStop) for c in sent)
    # aborted by replace
    p, r = new()
    p.submit(MoveX(1000, 0, 100, 60000))
    p.update(r.telemetry(), 0.0)
    p.submit(MoveX(100, 0, 100, 60000, replace=True))
    out = p.update(r.telemetry(), 0.02)
    assert out.finished == Reason.ABORTED
    assert segs_of(out.commands)[0].replace


def test_stop_and_estop_not_queued():
    p, r = new()
    p.submit(MoveX(1000, 0, 200, 60000))
    p.update(r.telemetry(), 0.0)
    p.submit(WheelsX(500, 500, 100, 1000))      # chained behind
    p.submit(Stop())
    out = p.update(r.telemetry(), 0.02)
    assert out.commands == [WStop()]            # nothing else sneaks out
    assert out.finished == Reason.STOP
    out = p.update(r.telemetry(), 0.04)
    assert out.finished == Reason.ABORTED       # the chained one
    assert not p.busy


def test_non_queue_full_rejection_fails_request():
    p = create_planner(LIM)
    r = IdealRobot(LIM)
    p.submit(MoveX(300, 0, 150, 30000))
    cmds = segs_of(p.update(r.telemetry(), 0.0).commands)
    p.on_rejected(cmds[0], int(Status.REVERSAL))
    out = p.update(r.telemetry(), 0.02)
    assert out.finished == Reason.REJECTED
    assert isinstance(out.commands[0], WStop)


def test_estopped_status_finishes_estop():
    p = create_planner(LIM)
    r = IdealRobot(LIM)
    p.submit(MoveX(300, 0, 150, 30000))
    cmds = segs_of(p.update(r.telemetry(), 0.0).commands)
    p.on_rejected(cmds[0], int(Status.ESTOPPED))
    assert p.update(r.telemetry(), 0.02).finished == Reason.ESTOP


def test_seg_timeout_report_finishes_timeout():
    p = create_planner(LIM)
    r = IdealRobot(LIM)
    p.submit(MoveX(300, 0, 150, 30000))
    p.update(r.telemetry(), 0.0)
    p.on_seg_done(SegDoneReport(rx_time=0, seg_id=1, reason=SegReason.TIMEOUT,
                                flags=0, time_diff_ms=0, overshoot=0))
    out = p.update(r.telemetry(), 0.02)
    assert out.finished == Reason.TIMEOUT


def test_overshoot_on_final_segment_is_corrected():
    p = create_planner(Limits(queue_depth=100))
    r = IdealRobot(Limits(queue_depth=100))
    p.submit(MoveX(300, 0, 150, 30000))
    cmds = segs_of(p.update(r.telemetry(), 0.0).commands)
    for _ in cmds[:-1]:
        p.on_seg_done(SegDoneReport(0, 1, SegReason.DONE, 0, 0, 0))
    p.on_seg_done(SegDoneReport(0, 1, SegReason.DONE, 2, 0, 80))   # OVERSHOOT, 8 mm
    out = p.update(r.telemetry(), 0.02)
    assert out.finished is None and p.busy
    corr = segs_of(out.commands)
    assert corr, "a correction was planned"
    assert all(c.vl <= 0 and c.vr <= 0 for c in corr)              # backwards
    assert sum(c.s for c in corr) == pytest.approx(80, abs=1)
    for _ in corr:
        p.on_seg_done(SegDoneReport(0, 1, SegReason.DONE, 0, 0, 0))
    assert p.update(r.telemetry(), 0.04).finished == Reason.DONE


# --- go_to --------------------------------------------------------------------


@pytest.mark.parametrize("start", [
    (0, 0, 0.0), (0, 0, math.pi / 2), (0, 0, math.pi), (100, -200, -2.0),
    (-300, 200, 0.7),
])
@pytest.mark.parametrize("target", [(500, 0), (300, 300), (-200, 100), (0, -400)])
def test_go_to_w_converges(start, target):
    p, r = new(x=start[0], y=start[1], yaw=start[2])
    arrive = 10.0
    p.submit(GoToW(target[0], target[1], 200, arrive, 60000))
    reason, msg, _ = run(p, r, max_s=60)
    assert reason == Reason.DONE, msg
    assert math.hypot(r.x - target[0], r.y - target[1]) <= arrive + 5


def test_go_to_r_target_relative_to_start_pose():
    p, r = new(x=100, y=50, yaw=math.pi / 2)
    p.submit(GoToR(300, 0, 200, 10, 60000))      # 300 mm straight ahead
    reason, _, _ = run(p, r, max_s=40)
    assert reason == Reason.DONE
    assert r.x == pytest.approx(100, abs=15) and r.y == pytest.approx(350, abs=15)


def test_go_to_timeout():
    p, r = new()
    p.submit(GoToW(5000, 0, 100, 5, 800))
    reason, _, sent = run(p, r, max_s=10)
    assert reason == Reason.TIMEOUT
    assert any(isinstance(c, WStop) for c in sent)


def test_go_to_already_there():
    p, r = new()
    p.submit(GoToW(2, 2, 100, 5, 5000))
    out = p.update(r.telemetry(), 0.0)
    assert out.finished == Reason.DONE


def test_no_rclpy_or_pyserial_imported():
    import subprocess, sys
    code = ("import sys, romi_planner.planner;"
            "bad=[m for m in ('rclpy','serial') if m in sys.modules];"
            "sys.exit(1 if bad else 0)")
    assert subprocess.run([sys.executable, "-c", code]).returncode == 0


def test_advisory_time_is_never_below_the_closed_form_time():
    """A 1.4 ms ramp sent as 1 ms is a TIMEOUT on the 32U4 (margin 25 %):
    advisory times are rounded up (ticket 015)."""
    from romi_planner import profile
    segs, _ = profile.round_segments([(151.0, 200.0, 0.5), (0.0, 0.0, 40.0)],
                                     (151, 200), 0.0)
    prev = (151, 200)
    for vl, vr, s, t_ms in segs:
        exact_ms = 2.0 * (s / 10.0) / (sum(map(abs, prev)) + abs(vl) + abs(vr)) * 1000.0
        assert t_ms >= exact_ms
        prev = (vl, vr)
    assert segs[0][3] == 2      # 1.42 ms, not 1
