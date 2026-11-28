"""Ideal in-test robot model for planner tests (spec 5.2 ramps, no slip)."""
from __future__ import annotations

import math
from collections import deque

from romi_link.telemetry import FastTelemetry, SegDone as SegDoneReport
from romi_planner.api import Limits
from romi_planner import profile
from romi_proto.messages import Estop, Jog, Seg, Stop, Status, SegReason, FastFlag


class IdealRobot:
    def __init__(self, limits: Limits, x=0.0, y=0.0, yaw=0.0, dt=0.002):
        self.lim = limits
        self.dt = dt
        self.t = 0.0
        self.x, self.y, self.yaw = x, y, yaw   # mm, mm, rad
        self.v = [0.0, 0.0]
        self.queue = deque()          # [seg, t_elapsed, T, v_start]
        self.cur = None
        self.jog = None               # [vl, vr, t_end]
        self.latched = False
        self.dist = [0.0, 0.0]        # travelled per wheel (signed, mm)
        self.done_reports = []
        self.rejected = []            # (cmd, status)
        self.seg_log = []
        self.accepted = []
        self.stopping = False

    # ---- commands
    def send(self, cmd):
        """Returns Status."""
        if self.latched and not isinstance(cmd, Estop):
            return Status.ESTOPPED
        if isinstance(cmd, Estop):
            self.latched = True
            self.queue.clear(); self.cur = None; self.jog = None
            self.v = [0.0, 0.0]
            return Status.OK
        if isinstance(cmd, Stop):
            self.queue.clear(); self.cur = None; self.jog = None
            self.stopping = True
            return Status.OK
        if isinstance(cmd, Jog):
            self.queue.clear(); self.cur = None; self.stopping = False
            self.jog = [cmd.vl, cmd.vr, self.t + cmd.time / 1000.0]
            return Status.OK
        if isinstance(cmd, Seg):
            vs = (self.v[0], self.v[1])
            # validate like the firmware
            prev = vs if (cmd.flags & 1 or not (self.queue or self.cur)) else (
                (self.queue[-1][0].vl, self.queue[-1][0].vr) if self.queue else
                (self.cur[0].vl, self.cur[0].vr))
            if prev[0] * cmd.vl < 0 or prev[1] * cmd.vr < 0:
                return Status.REVERSAL
            if abs(prev[0]) + abs(prev[1]) + abs(cmd.vl) + abs(cmd.vr) == 0:
                return Status.REST_TO_REST
            if cmd.flags & 1:
                self.queue.clear(); self.cur = None
            else:
                if len(self.queue) + (1 if self.cur else 0) >= self.lim.queue_depth:
                    return Status.QUEUE_FULL
            self.jog = None; self.stopping = False
            self.queue.append([cmd, 0.0, None, None])
            self.accepted.append(cmd)
            return Status.OK
        return Status.OK

    # ---- time
    def step(self):
        dt = self.dt
        if self.stopping:
            a = self.lim.max_accel_mm_s2 * dt
            for i in (0, 1):
                self.v[i] = max(0.0, self.v[i] - a) if self.v[i] > 0 else min(0.0, self.v[i] + a)
            if self.v == [0.0, 0.0]:
                self.stopping = False
        elif self.jog is not None:
            tgt = (self.jog[0], self.jog[1]) if self.t < self.jog[2] else (0.0, 0.0)
            a = self.lim.max_accel_mm_s2 * dt
            for i in (0, 1):
                d = tgt[i] - self.v[i]
                self.v[i] += max(-a, min(a, d))
        else:
            if self.cur is None and self.queue:
                self.cur = self.queue.popleft()
                seg = self.cur[0]
                self.cur[3] = (self.v[0], self.v[1])
                self.cur[2] = profile.segment_time_s(self.cur[3], (seg.vl, seg.vr), seg.s / 10.0)
                self.cur[1] = 0.0
            if self.cur is not None:
                seg, te, T, vs = self.cur
                te = min(T, te + dt)
                self.cur[1] = te
                f = te / T
                self.v = [vs[0] + (seg.vl - vs[0]) * f, vs[1] + (seg.vr - vs[1]) * f]
                if te >= T:
                    self.done_reports.append(SegDoneReport(
                        rx_time=self.t, seg_id=0, reason=SegReason.DONE, flags=0,
                        time_diff_ms=0, overshoot=0))
                    self.cur = None
        # integrate
        dl, dr = self.v[0] * dt, self.v[1] * dt
        self.dist[0] += dl; self.dist[1] += dr
        d = (dl + dr) / 2.0
        dth = (dr - dl) / self.lim.track_width_mm
        self.x += d * math.cos(self.yaw + dth / 2)
        self.y += d * math.sin(self.yaw + dth / 2)
        self.yaw += dth
        self.t += dt

    def telemetry(self) -> FastTelemetry:
        flags = FastFlag.CONFIGURED
        if self.latched:
            flags |= FastFlag.ESTOP_LATCHED
        if self.cur or self.queue:
            flags |= FastFlag.MOVING
        return FastTelemetry(
            rx_time=self.t, report_seq=0, t_ms=int(self.t * 1000), ack_seq=0, ack_status=0,
            seg_id=1 if self.cur else 0,
            queue=len(self.queue) + (1 if self.cur else 0), flags=int(flags),
            enc_l=0, enc_r=0, vel_l=int(self.v[0]), vel_r=int(self.v[1]),
            ref_l=int(round(self.v[0])), ref_r=int(round(self.v[1])),
            yaw=int(round(math.degrees(self.yaw) * 100)),
            x=int(round(self.x * 10)), y=int(round(self.y * 10)),
            gyro=(0, 0, 0), accel=(0, 0, 0))


def run(planner, robot, max_s=60.0, hook=None):
    """Drive planner and robot together. Returns (reason, message, commands)."""
    sent = []
    while robot.t < max_s:
        for _ in range(10):      # 2 ms physics, 20 ms telemetry
            robot.step()
        for d in robot.done_reports:
            planner.on_seg_done(d)
        robot.done_reports.clear()
        out = planner.update(robot.telemetry(), robot.t)
        for cmd in out.commands:
            sent.append(cmd)
            st = robot.send(cmd)
            if st != Status.OK:
                planner.on_rejected(cmd, int(st))
        if hook:
            hook(robot, planner)
        if out.finished is not None:
            return out.finished, out.message, sent
    return None, "no finish", sent
