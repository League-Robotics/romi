"""Trapezoidal profile math (spec 5.1, 5.2). Pure functions, floats in mm and mm/s.

A *raw segment* is ``(end_vl, end_vr, s_mm)``. ``decompose`` turns a wheel
displacement into raw segments that start from a given wheel velocity and end
at rest. ``round_segments`` converts to wire integers with a carried rounding
remainder so that chained requests do not drift.
"""
from __future__ import annotations

import math
from typing import List, Tuple

Vec = Tuple[float, float]
RawSeg = Tuple[float, float, float]

EPS_MM = 0.05          # below this total wheel travel a request is a no-op
MIN_PEAK_MM_S = 1.0


def wheel_distances(distance_mm: float, rotation_rad: float,
                    track_mm: float) -> Vec:
    """Body displacement and heading change -> signed wheel distances."""
    half = track_mm * rotation_rad / 2.0
    return distance_mm - half, distance_mm + half


def s_bound_mm(d_left: float, d_right: float) -> float:
    """Spec 5.1: ``s = |dL| + |dR|`` (= ``max(2d, b*theta)`` for a body move)."""
    return abs(d_left) + abs(d_right)


def segment_time_s(v_start: Vec, v_end: Vec, s_mm: float) -> float:
    """Spec 5.2: ``T = 2s / (sigma_start + sigma_end)``."""
    sigma = abs(v_start[0]) + abs(v_start[1]) + abs(v_end[0]) + abs(v_end[1])
    if sigma <= 0:
        raise ValueError("rest to rest segment")
    return 2.0 * s_mm / sigma


def segment_wheel_travel(v_start: Vec, v_end: Vec, s_mm: float) -> Vec:
    """Spec 5.2: each wheel's signed distance is its average velocity times T."""
    t = segment_time_s(v_start, v_end, s_mm)
    return ((v_start[0] + v_end[0]) / 2.0 * t,
            (v_start[1] + v_end[1]) / 2.0 * t)


def body_from_wheels(d_left: float, d_right: float, track_mm: float) -> Vec:
    """Closed form: body distance and heading change from wheel distances."""
    return (d_left + d_right) / 2.0, (d_right - d_left) / track_mm


def wheel_accel(u_left: float, u_right: float, track_mm: float,
                max_accel: float, max_alpha: float) -> float:
    """Acceleration of the faster wheel such that the body acceleration and the
    yaw acceleration both stay within limits for wheel direction ``u``."""
    a = max_accel
    du = abs(u_right - u_left)
    if du > 1e-9:
        a = min(a, max_alpha * track_mm / du)
    return a


def decompose(d_left: float, d_right: float, cruise: float, v0: Vec,
              track_mm: float, max_accel: float, max_alpha: float) -> List[RawSeg]:
    """Segments that travel ``(d_left, d_right)`` from wheel velocity ``v0`` and
    end at rest: accelerate, cruise, decelerate. An intermediate segment that
    stops a wheel first is inserted when a wheel would reverse (spec 5.5 rule 4).
    Never produces rest-to-rest or opposite-sign-per-wheel segments."""
    segs: List[RawSeg] = []
    vl, vr = float(v0[0]), float(v0[1])
    dl, dr = float(d_left), float(d_right)
    for _ in range(2):
        if s_bound_mm(dl, dr) < EPS_MM:
            return segs
        m = max(abs(dl), abs(dr))
        ul, ur = dl / m, dr / m
        if vl * ul < 0 or vr * ur < 0:
            # Reversal: stop first, then plan from rest.
            vm = max(abs(vl), abs(vr))
            a = wheel_accel(vl / vm, vr / vm, track_mm, max_accel, max_alpha)
            t = vm / a
            segs.append((0.0, 0.0, (abs(vl) + abs(vr)) * t / 2.0))
            dl -= vl * t / 2.0
            dr -= vr * t / 2.0
            vl = vr = 0.0
            continue
        break
    if s_bound_mm(dl, dr) < EPS_MM:
        return segs
    m = max(abs(dl), abs(dr))
    ul, ur = dl / m, dr / m
    a = wheel_accel(ul, ur, track_mm, max_accel, max_alpha)
    w0 = max(0.0, (vl * ul + vr * ur) / (ul * ul + ur * ur))
    wp = min(cruise, math.sqrt(a * m + w0 * w0 / 2.0))
    wp = max(wp, w0, MIN_PEAK_MM_S)
    ramp = None
    for _ in range(12):
        v1 = (wp * ul, wp * ur)
        if max(abs(v1[0] - vl), abs(v1[1] - vr)) < 0.5:
            ramp = ((0.0, 0.0), 0.0)
            break
        t = max(abs(v1[0] - vl), abs(v1[1] - vr)) / a
        trav = ((vl + v1[0]) / 2.0 * t, (vr + v1[1]) / 2.0 * t)
        rl, rr = dl - trav[0], dr - trav[1]
        eps = 1e-6
        if rl * ul >= -eps and rr * ur >= -eps:
            ramp = (trav, s_bound_mm(*trav))
            break
        wp = max(wp * 0.7, MIN_PEAK_MM_S)
    if ramp is None:
        # Cannot stop in the distance: brake at the limit (rule 2: overshoot).
        return segs + [(0.0, 0.0, s_bound_mm(dl, dr))]
    trav, s_ramp = ramp
    v1 = (wp * ul, wp * ur)
    if s_ramp > 0:
        segs.append((v1[0], v1[1], s_ramp))
    rl, rr = dl - trav[0], dr - trav[1]
    if s_bound_mm(rl, rr) < EPS_MM:
        # Everything was consumed by the ramp; make sure we end at rest.
        if segs and (segs[-1][0] != 0.0 or segs[-1][1] != 0.0):
            lastl, lastr, lasts = segs[-1]
            segs[-1] = (0.0, 0.0, lasts)
        return segs
    m2 = max(abs(rl), abs(rr))
    u2 = (rl / m2, rr / m2)
    a2 = wheel_accel(u2[0], u2[1], track_mm, max_accel, max_alpha)
    decel_len = wp * wp / (2.0 * a2)
    sig = abs(u2[0]) + abs(u2[1])
    total_sigma = s_bound_mm(rl, rr)
    cruise_len = m2 - decel_len
    if cruise_len > 1e-6 and wp > 0:
        s_c = cruise_len * sig
        segs.append((wp * u2[0], wp * u2[1], s_c))
        segs.append((0.0, 0.0, total_sigma - s_c))
    else:
        segs.append((0.0, 0.0, total_sigma))
    return segs


def _round_half_up(x: float) -> int:
    return int(math.floor(x + 0.5))


def round_vel(x: float) -> int:
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def _advisory_ms(units: int, sigma: int) -> int:
    """Advisory time ``T = 2s / sigma`` in whole milliseconds, rounded UP.

    The 32U4 ends a segment with TIMEOUT when it runs longer than the advisory
    time plus a margin (CONFIG ``timeout_margin``, 25 %). Rounding to nearest
    can make a very short segment's advisory time 30-50 % too small (1.4 ms
    sent as 1 ms), which the firmware then reports as TIMEOUT. Found by the
    ticket 015 integration tests: ``go_to`` re-plans from the current velocity
    and produced exactly such sub-millisecond ramps.
    """
    t_ms = math.ceil(2.0 * (units / 10.0) / sigma * 1000.0 - 1e-9)
    return max(1, min(65535, t_ms))


def round_segments(segs: List[RawSeg], v_start: Tuple[int, int],
                   carry_units: float) -> Tuple[List[Tuple[int, int, int, int]], float]:
    """Convert raw segments to ``(vl, vr, s_units, time_ms)`` wire integers.

    ``s`` is in 0.1 mm. The rounding error of the cumulative distance is
    carried: the second return value is the new carry (|carry| <= 0.5 unit)
    to hand to the next request. A segment whose distance rounds to zero (or
    that would be rest to rest) is dropped and its distance goes to the carry.
    """
    out: List[Tuple[int, int, int, int]] = []
    cum = 0.0
    done = 0
    prev = (int(v_start[0]), int(v_start[1]))
    for vl, vr, s_mm in segs:
        cum += s_mm * 10.0
        c = _round_half_up(cum + carry_units)
        units = c - done
        end = (round_vel(vl), round_vel(vr))
        sigma = abs(prev[0]) + abs(prev[1]) + abs(end[0]) + abs(end[1])
        if units <= 0 or sigma == 0:
            continue  # remainder stays in cum, so it lands in the carry
        done = c
        t_ms = _advisory_ms(units, sigma)
        out.append((end[0], end[1], units, t_ms))
        prev = end
    if out and (out[-1][0] or out[-1][1]):
        # A dropped final segment must not leave the robot moving: end the last
        # kept segment at rest instead (same distance, deceleration).
        units = out[-1][2]
        before = (out[-2][0], out[-2][1]) if len(out) > 1 else (int(v_start[0]), int(v_start[1]))
        sigma = abs(before[0]) + abs(before[1])
        out[-1] = (0, 0, units, _advisory_ms(units, max(1, sigma)))
    return out, carry_units + cum - done
