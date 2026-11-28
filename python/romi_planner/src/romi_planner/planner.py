"""Motion planner implementation (spec 4, 5; UC-001..UC-008).

Pure Python state machine: no ROS, no IO, no wall clock (``now`` is passed to
``update``). Outputs are ``romi_proto.messages`` objects.

Behaviour summary
-----------------
* ``MoveV`` / ``WheelsV`` become a ``Jog`` (always replaces; ``time`` is the
  expiry). The request finishes (``DONE``) when the jog expires.
* ``MoveX`` / ``WheelsX`` / ``GoTo*`` become trapezoids of ``Seg`` messages
  (accelerate, cruise, decelerate), see ``profile.py``. Rounding remainders
  are carried across requests so chained distances do not drift.
* Chained requests are planned from the tail velocity of what is already
  queued; a replace request aborts everything and is planned from the
  current reference velocity (the latest telemetry ``ref_l``/``ref_r``).
* Segments are emitted as the 32U4 queue has room (telemetry ``queue`` and
  the planner's own count of segments in flight). A ``QUEUE_FULL`` ack puts the
  command back at the head of the to-send list; it is resent in order.
* Segment ids are not known to the planner (the link client owns sequence
  numbers). ``SegDone`` reports are matched to emitted segments in order.
  Reasons ``REPLACED``, ``STOPPED`` and ``ESTOP`` are ignored (they belong to
  segments the planner itself already abandoned).
* ``Stop`` / ``Estop`` are never queued: they are emitted first in the next
  ``update`` and finish the active request.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Tuple

from romi_link.telemetry import FastFlag, FastTelemetry, SegDone as SegDoneReport
from romi_link.telemetry import SegDoneFlag, SegReason, Status
from romi_proto.messages import (
    MOTION_FLAG_REPLACE, Command, Estop as WireEstop, Jog, Seg, Stop as WireStop,
)

from romi_planner import profile
from romi_planner.api import (
    EStop, GoToR, GoToW, LimitError, Limits, MoveV, MoveX, Planner,
    PlannerOutput, Reason, Request, Stop, WheelsV, WheelsX,
)

REPLAN_PERIOD_S = 0.25          # go_to re-solve interval
PIVOT_ENTER_RAD = 1.0           # bearing above which go_to pivots first
PIVOT_EXIT_RAD = 0.2
OVERSHOOT_MIN_UNITS = 30        # 3 mm: smaller overshoot is not corrected
CORRECTION_SPEED_MM_S = 50.0
LATCH_FRAMES = 3                # frames of ESTOP_LATCHED before aborting
HOLD_FRAMES = 2                 # frames to wait after a QUEUE_FULL
STALE_FRAMES = 6                # frames of lower queue before resync (must exceed the
                                # link client's SEG_DONE inference grace, 3 frames)


@dataclass
class _Req:
    request: Request
    kind: str                       # "jog" | "x" | "goto"
    started: Optional[float] = None
    deadline: Optional[float] = None
    planned: bool = False
    total_segs: int = 0
    done_segs: int = 0
    last_dir: Tuple[float, float] = (1.0, 1.0)
    corrected: bool = False
    frames_since_emit: int = -1     # -1: nothing emitted yet
    # go_to state
    target: Optional[Tuple[float, float]] = None
    arrive_mm: float = 5.0
    last_plan: float = -1e9
    pivoting: bool = False
    # jog state
    jog_end: Optional[float] = None


@dataclass
class _Pending:
    idx: int
    cmd: Command
    req: _Req
    final: bool = False
    acked: bool = False     # the 32U4 accepted it (OK ack seen); only then can the
                            # queue depth in telemetry be compared with it


@dataclass
class _Params:
    wheels: Tuple[float, float]
    cruise: float


class MotionPlanner:
    def __init__(self, limits: Limits) -> None:
        self.limits = limits
        self._reqs: Deque[_Req] = deque()
        self._pending: List[_Pending] = []
        self._inflight: Deque[_Pending] = deque()
        self._immediate: List[Command] = []
        self._finished: Deque[Tuple[Reason, str]] = deque()
        self._tail: Tuple[int, int] = (0, 0)
        self._carry = 0.0
        self._idx = 0
        self._tlm: Optional[FastTelemetry] = None
        self._hold_frames = 0
        self._stale = 0
        self._resynced = 0   # segments dropped by resync that an inferred SEG_DONE may still report
        self._emitted_this_update = False

    # --- public API -----------------------------------------------------------

    @property
    def busy(self) -> bool:
        return bool(self._reqs or self._finished or self._immediate)

    def submit(self, request: Request) -> None:
        if isinstance(request, Stop):
            self._immediate_stop(WireStop(), Reason.STOP, "stop")
            return
        if isinstance(request, EStop):
            self._immediate_stop(WireEstop(), Reason.ESTOP, "estop")
            return
        self._check(request)
        replace = isinstance(request, (MoveV, WheelsV)) or getattr(request, "replace", False)
        if replace:
            self._abort_all("replaced by a new request")
        kind = "jog" if isinstance(request, (MoveV, WheelsV)) else (
            "goto" if isinstance(request, (GoToR, GoToW)) else "x")
        self._reqs.append(_Req(request=request, kind=kind))

    def update(self, telemetry: FastTelemetry, now: float) -> PlannerOutput:
        self._tlm = telemetry
        out = PlannerOutput()
        out.commands.extend(self._immediate)
        self._immediate = []
        self._emitted_this_update = False

        head = self._reqs[0] if self._reqs else None
        if head is not None and head.started is None:
            head.started = now
            head.deadline = now + self._timeout_s(head.request)

        self._check_latch(telemetry, out)
        self._check_timeout(now, out)
        self._plan_unplanned(telemetry, now)
        self._run_goto(telemetry, now)
        self._check_jog_expiry(now)
        self._emit(telemetry, out)
        self._resync(telemetry)
        for r in self._reqs:
            if r.frames_since_emit >= 0:
                r.frames_since_emit += 1
        if self._finished:
            reason, message = self._finished.popleft()
            out.finished = reason
            out.message = message
        return out

    def on_seg_done(self, done: SegDoneReport) -> None:
        reason = done.reason
        if reason == SegReason.EXPIRED:
            if self._reqs and self._reqs[0].kind == "jog":
                self._finish_head(Reason.DONE, "jog expired")
            return
        if reason not in (SegReason.DONE, SegReason.TIMEOUT):
            return
        if getattr(done, "inferred", False) and self._resynced > 0:
            # the resync already accounted for this segment: do not count it twice
            self._resynced -= 1
            return
        if not self._inflight:
            return
        seg = self._inflight.popleft()
        req = seg.req
        if req not in self._reqs:
            return
        req.done_segs += 1
        if reason == SegReason.TIMEOUT:
            self._fail_head_to_stop(Reason.TIMEOUT, "segment timed out on the 32U4")
            return
        if seg.final and not req.corrected and req.kind == "x":
            if (done.flags & SegDoneFlag.OVERSHOOT) and done.overshoot >= OVERSHOOT_MIN_UNITS:
                self._plan_correction(req, done.overshoot)
                req.corrected = True
                if req.total_segs > req.done_segs:
                    return
        if req.planned and req.done_segs >= req.total_segs and req.kind == "x":
            self._finish(req, Reason.DONE, "")

    def on_acked(self, command: Command) -> None:
        """The 32U4 acknowledged ``command`` with OK: it is now in its queue
        (or already executing). Until then the stale-queue resync must not
        treat the segment as finished."""
        for e in self._inflight:
            if e.cmd is command:
                e.acked = True
                return
        for e in self._inflight:
            if e.cmd == command and not e.acked:
                e.acked = True
                return

    def on_rejected(self, command: Command, status: int) -> None:
        entry = next((e for e in self._inflight if e.cmd is command), None)
        if entry is None:
            for e in self._inflight:
                if e.cmd == command:
                    entry = e
        if entry is None:
            return
        if status == Status.QUEUE_FULL and isinstance(command, Seg):
            self._inflight.remove(entry)
            self._pending.append(entry)
            self._pending.sort(key=lambda p: p.idx)
            self._hold_frames = HOLD_FRAMES   # back off, then resend in order
            return
        req = entry.req
        self._inflight.remove(entry)
        if req in self._reqs:
            reason = Reason.ESTOP if status == Status.ESTOPPED else Reason.REJECTED
            self._fail_head_to_stop(reason, f"32U4 rejected the command (status {int(status)})")

    # --- limits ---------------------------------------------------------------

    def _check(self, req: Request) -> None:
        lim = self.limits
        b = lim.track_width_mm

        def wheel(v: float) -> None:
            if abs(v) > lim.max_wheel_speed_mm_s + 1e-9:
                raise LimitError(
                    f"wheel speed {v:.1f} mm/s exceeds {lim.max_wheel_speed_mm_s}")

        def body(vl: float, vr: float) -> None:
            wheel(vl)
            wheel(vr)
            v = (vl + vr) / 2.0
            w = (vr - vl) / b
            if abs(v) > lim.max_v_mm_s + 1e-9:
                raise LimitError(f"body speed {v:.1f} mm/s exceeds {lim.max_v_mm_s}")
            if abs(w) > lim.max_omega_rad_s + 1e-9:
                raise LimitError(f"yaw rate {w:.2f} rad/s exceeds {lim.max_omega_rad_s}")

        if isinstance(req, WheelsV):
            self._check_duration(req.duration_ms)
            body(req.left_mm_s, req.right_mm_s)
        elif isinstance(req, MoveV):
            self._check_duration(req.duration_ms)
            body(req.v_x_mm_s - req.omega_rad_s * b / 2.0,
                 req.v_x_mm_s + req.omega_rad_s * b / 2.0)
        elif isinstance(req, (MoveX, WheelsX)):
            self._check_timeout_ms(req.timeout_ms)
            if not 0 < req.cruise_mm_s:
                raise LimitError("cruise speed must be positive")
            if isinstance(req, MoveX):
                dl, dr = profile.wheel_distances(req.distance_mm, req.rotation_rad, b)
            else:
                dl, dr = req.left_mm, req.right_mm
            m = max(abs(dl), abs(dr))
            if m > 0:
                body(req.cruise_mm_s * dl / m, req.cruise_mm_s * dr / m)
            else:
                wheel(req.cruise_mm_s)
        elif isinstance(req, (GoToR, GoToW)):
            self._check_timeout_ms(req.timeout_ms)
            if not 0 < req.speed_mm_s:
                raise LimitError("speed must be positive")
            wheel(req.speed_mm_s)
            if req.arrive_mm < 0:
                raise LimitError("arrival tolerance must not be negative")
        else:
            raise LimitError(f"unknown request {req!r}")

    @staticmethod
    def _check_duration(ms: int) -> None:
        if not 0 < ms <= 65535:
            raise LimitError(f"duration {ms} ms outside 1..65535")

    @staticmethod
    def _check_timeout_ms(ms: int) -> None:
        if ms <= 0:
            raise LimitError("timeout must be positive")

    @staticmethod
    def _timeout_s(req: Request) -> float:
        ms = getattr(req, "timeout_ms", None)
        if ms is None:
            ms = req.duration_ms  # type: ignore[union-attr]
        return ms / 1000.0

    # --- aborting / finishing -------------------------------------------------

    def _immediate_stop(self, cmd: Command, reason: Reason, text: str) -> None:
        self._immediate.append(cmd)
        first = True
        while self._reqs:
            self._reqs.popleft()
            if first:
                self._finished.append((reason, text))
                first = False
            else:
                self._finished.append((Reason.ABORTED, "aborted by " + text))
        self._clear_queues()

    def _abort_all(self, text: str) -> None:
        while self._reqs:
            self._reqs.popleft()
            self._finished.append((Reason.ABORTED, text))
        self._clear_queues()

    def _clear_queues(self) -> None:
        self._pending.clear()
        self._inflight.clear()
        self._tail = (0, 0)
        self._hold_frames = 0
        self._resynced = 0

    def _finish(self, req: _Req, reason: Reason, text: str) -> None:
        if req in self._reqs:
            self._reqs.remove(req)
            self._finished.append((reason, text))

    def _finish_head(self, reason: Reason, text: str) -> None:
        if self._reqs:
            self._finish(self._reqs[0], reason, text)

    def _fail_head_to_stop(self, reason: Reason, text: str) -> None:
        """Finish the head request with ``reason`` and stop the robot; requests
        behind it are aborted because the queue is cleared by Stop."""
        self._immediate.append(WireStop())
        first = True
        while self._reqs:
            self._reqs.popleft()
            self._finished.append((reason, text) if first
                                  else (Reason.ABORTED, "aborted after " + reason.value))
            first = False
        self._clear_queues()

    def _check_timeout(self, now: float, out: PlannerOutput) -> None:
        if not self._reqs:
            return
        head = self._reqs[0]
        if head.deadline is not None and now >= head.deadline and head.kind != "jog":
            self._fail_head_to_stop(Reason.TIMEOUT, "request timed out")
            out.commands.extend(self._immediate)
            self._immediate = []

    def _check_latch(self, tlm: FastTelemetry, out: PlannerOutput) -> None:
        if not (tlm.flags & FastFlag.ESTOP_LATCHED) or not self._reqs:
            return
        head = self._reqs[0]
        if head.frames_since_emit >= LATCH_FRAMES:
            self._clear_queues()
            first = True
            while self._reqs:
                self._reqs.popleft()
                self._finished.append((Reason.ESTOP, "estop latched") if first
                                      else (Reason.ABORTED, "aborted after estop"))
                first = False

    # --- planning -------------------------------------------------------------

    def _start_velocity(self, replace_or_idle: bool) -> Tuple[int, int]:
        if replace_or_idle and self._tlm is not None:
            return (self._tlm.ref_l, self._tlm.ref_r)
        return self._tail

    def _plan_unplanned(self, tlm: FastTelemetry, now: float) -> None:
        for req in list(self._reqs):
            if req.planned:
                continue
            r = req.request
            replace = req.kind == "jog" or getattr(r, "replace", False)
            if req.kind == "jog":
                self._plan_jog(req, now)
            elif req.kind == "x":
                idle = not self._pending and not self._inflight
                v0 = self._start_velocity(replace or idle)
                dl, dr, cruise = self._x_params(r)
                req.planned = True
                self._plan_x(req, dl, dr, cruise, v0, replace, use_carry=True)
            else:
                req.planned = True   # go_to plans itself in _run_goto
                self._init_goto(req, tlm)

    def _x_params(self, r: Request) -> Tuple[float, float, float]:
        if isinstance(r, MoveX):
            dl, dr = profile.wheel_distances(r.distance_mm, r.rotation_rad,
                                             self.limits.track_width_mm)
        else:
            dl, dr = r.left_mm, r.right_mm  # type: ignore[union-attr]
        return dl, dr, min(r.cruise_mm_s, self.limits.max_wheel_speed_mm_s)  # type: ignore[union-attr]

    def _plan_jog(self, req: _Req, now: float) -> None:
        r = req.request
        b = self.limits.track_width_mm
        if isinstance(r, WheelsV):
            vl, vr = r.left_mm_s, r.right_mm_s
        else:
            vl = r.v_x_mm_s - r.omega_rad_s * b / 2.0   # type: ignore[union-attr]
            vr = r.v_x_mm_s + r.omega_rad_s * b / 2.0   # type: ignore[union-attr]
        jog = Jog(vl=profile.round_vel(vl), vr=profile.round_vel(vr), s=0,
                  time=int(r.duration_ms), flags=0)       # type: ignore[union-attr]
        self._pending.clear()
        self._inflight.clear()
        self._queue_cmd(jog, req)
        req.planned = True
        req.jog_end = (req.started if req.started is not None else now) \
            + r.duration_ms / 1000.0                       # type: ignore[union-attr]
        self._tail = (jog.vl, jog.vr)

    def _plan_x(self, req: _Req, dl: float, dr: float, cruise: float,
                v0: Tuple[int, int], replace: bool, use_carry: bool,
                final_flag: bool = True) -> int:
        raw = profile.decompose(dl, dr, cruise, (float(v0[0]), float(v0[1])),
                                self.limits.track_width_mm,
                                self.limits.max_accel_mm_s2,
                                self.limits.max_alpha_rad_s2)
        carry = self._carry if use_carry else 0.0
        segs, new_carry = profile.round_segments(raw, v0, carry)
        if use_carry:
            self._carry = new_carry
        m = max(abs(dl), abs(dr))
        if m > 0:
            req.last_dir = (dl / m, dr / m)
        if not segs and (v0[0] or v0[1]):
            # Nothing to travel but the robot is moving: bring it to rest.
            self._immediate.append(WireStop())
        first = True
        for i, (vl, vr, s, t_ms) in enumerate(segs):
            flags = MOTION_FLAG_REPLACE if (first and replace) else 0
            first = False
            cmd = Seg(vl=vl, vr=vr, s=s, time=t_ms, flags=flags)
            self._queue_cmd(cmd, req, final=(final_flag and i == len(segs) - 1))
        req.total_segs += len(segs)
        self._tail = (segs[-1][0], segs[-1][1]) if segs else self._tail
        if not segs and req.kind == "x":
            self._finish(req, Reason.DONE, "nothing to do")
        return len(segs)

    def _plan_correction(self, req: _Req, overshoot_units: int) -> None:
        ul, ur = req.last_dir
        sig = abs(ul) + abs(ur)
        mm = overshoot_units / 10.0
        dl, dr = -ul / sig * mm, -ur / sig * mm
        self._plan_x(req, dl, dr, CORRECTION_SPEED_MM_S, (0, 0), False,
                     use_carry=False, final_flag=False)

    def _queue_cmd(self, cmd: Command, req: _Req, final: bool = False) -> None:
        self._idx += 1
        self._pending.append(_Pending(self._idx, cmd, req, final))

    # --- go_to ----------------------------------------------------------------

    def _pose(self, tlm: FastTelemetry) -> Tuple[float, float, float]:
        return tlm.x / 10.0, tlm.y / 10.0, math.radians(tlm.yaw / 100.0)

    def _init_goto(self, req: _Req, tlm: FastTelemetry) -> None:
        r = req.request
        req.arrive_mm = max(float(r.arrive_mm), 2.0)  # type: ignore[union-attr]
        if isinstance(r, GoToW):
            req.target = (r.x_mm, r.y_mm)
        else:
            x, y, yaw = self._pose(tlm)
            c, s = math.cos(yaw), math.sin(yaw)
            req.target = (x + c * r.x_mm - s * r.y_mm,    # type: ignore[union-attr]
                          y + s * r.x_mm + c * r.y_mm)    # type: ignore[union-attr]

    def _run_goto(self, tlm: FastTelemetry, now: float) -> None:
        if not self._reqs:
            return
        req = self._reqs[0]
        if req.kind != "goto" or req.target is None:
            return
        r = req.request
        x, y, yaw = self._pose(tlm)
        dx, dy = req.target[0] - x, req.target[1] - y
        dist = math.hypot(dx, dy)
        if dist <= req.arrive_mm:
            if tlm.ref_l or tlm.ref_r or self._inflight or self._pending:
                self._immediate.append(WireStop())
                self._clear_queues()
            self._finish(req, Reason.DONE, "arrived")
            return
        idle = not self._pending and not self._inflight
        if not (idle or now - req.last_plan >= REPLAN_PERIOD_S):
            return
        # Re-solve from the current pose.
        c, s = math.cos(-yaw), math.sin(-yaw)
        xr, yr = c * dx - s * dy, s * dx + c * dy
        alpha = math.atan2(yr, xr)
        b = self.limits.track_width_mm
        speed = min(r.speed_mm_s, self.limits.max_wheel_speed_mm_s)  # type: ignore[union-attr]
        if req.pivoting and abs(alpha) < PIVOT_EXIT_RAD:
            req.pivoting = False
        elif not req.pivoting and abs(alpha) > PIVOT_ENTER_RAD:
            req.pivoting = True
        if req.pivoting:
            dl, dr = profile.wheel_distances(0.0, alpha, b)
        else:
            if abs(alpha) < 1e-3:
                d = dist
            else:
                d = dist * alpha / math.sin(alpha)
            dl, dr = profile.wheel_distances(d, 2.0 * alpha, b)
        m = max(abs(dl), abs(dr))
        if m > 0:
            speed = self._cap_speed(speed, dl / m, dr / m)
        v0 = (tlm.ref_l, tlm.ref_r)
        self._pending.clear()
        self._inflight.clear()
        req.total_segs = req.done_segs = 0
        n = self._plan_x(req, dl, dr, speed, v0, True, use_carry=False,
                         final_flag=False)
        req.last_plan = now
        if n == 0 and not (tlm.ref_l or tlm.ref_r):
            self._finish(req, Reason.DONE, "arrived")

    def _cap_speed(self, speed: float, ul: float, ur: float) -> float:
        lim = self.limits
        b = lim.track_width_mm
        w = abs(ur - ul) / b
        if w > 1e-9:
            speed = min(speed, lim.max_omega_rad_s / w)
        v = abs(ul + ur) / 2.0
        if v > 1e-9:
            speed = min(speed, lim.max_v_mm_s / v)
        return max(speed, 1.0)

    # --- jog expiry -----------------------------------------------------------

    def _check_jog_expiry(self, now: float) -> None:
        if not self._reqs:
            return
        req = self._reqs[0]
        if req.kind == "jog" and req.jog_end is not None and now >= req.jog_end:
            self._finish(req, Reason.DONE, "jog expired")

    # --- emission -------------------------------------------------------------

    def _free_slots(self, tlm: FastTelemetry) -> int:
        depth = self.limits.queue_depth
        if self._hold_frames > 0:
            self._hold_frames -= 1
            return 0
        used = max(len(self._inflight), tlm.queue)
        return max(0, depth - used)

    def _emit(self, tlm: FastTelemetry, out: PlannerOutput) -> None:
        out.commands.extend(self._immediate)
        self._immediate = []
        free = self._free_slots(tlm)
        while self._pending:
            p = self._pending[0]
            is_replace = isinstance(p.cmd, Jog) or (
                isinstance(p.cmd, Seg) and p.cmd.replace)
            if isinstance(p.cmd, Jog):
                pass
            elif not is_replace and free <= 0:
                break
            if p.req not in self._reqs:
                self._pending.pop(0)
                continue
            self._pending.pop(0)
            out.commands.append(p.cmd)
            self._emitted_this_update = True
            if isinstance(p.cmd, Seg):
                self._inflight.append(p)
                free = free - 1 if not is_replace else self.limits.queue_depth - 1
            p.req.frames_since_emit = max(p.req.frames_since_emit, 0)

    def _resync(self, tlm: FastTelemetry) -> None:
        """If the 32U4 reports a shorter queue than the number of segments the
        planner knows it ACKNOWLEDGED, for several consecutive frames with no
        new emission, a SegDone was lost: drop the oldest acknowledged entries.
        A segment still waiting for its ACK (the link resends until acked) is
        not in the 32U4's queue yet and must never be counted as finished."""
        acked = [e for e in self._inflight if e.acked]
        if self._emitted_this_update or len(acked) <= tlm.queue:
            self._stale = 0
            return
        self._stale += 1
        if self._stale < STALE_FRAMES:
            return
        for seg in acked[: len(acked) - tlm.queue]:
            self._inflight.remove(seg)
            self._resynced += 1
            seg.req.done_segs += 1
            if (seg.final and seg.req.kind == "x" and seg.req.planned
                    and seg.req.done_segs >= seg.req.total_segs):
                self._finish(seg.req, Reason.DONE, "")
        self._stale = 0


def create_planner(limits: Limits) -> Planner:
    return MotionPlanner(limits)
