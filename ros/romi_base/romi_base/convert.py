"""Pure conversions between ROS (SI) units and the wire/planner units, and from
telemetry to the values the ROS messages carry. No ROS imports.

Wire units (spec 14): mm, mm/s, 0.1 mm (pose x, y), 0.01 degree (yaw), raw IMU
counts, mV. ROS side: m, m/s, rad, rad/s, V.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from romi_link.telemetry import FastFlag, FastTelemetry, SlowTelemetry

# romi_fw/hal.h: kGyroMicroDpsPerLsb = 8750 (8.75 mdps), kAccelMicroGPerLsb = 61.
GYRO_RAD_S_PER_COUNT = 8750e-6 * math.pi / 180.0
ACCEL_M_S2_PER_COUNT = 61e-6 * 9.80665

KIND_IMPACT = 0   # Bump.KIND_IMPACT
KIND_SKID = 1     # Bump.KIND_SKID


# --- SI -> wire/planner units ----------------------------------------------------

def m_to_mm(v: float) -> float:
    return v * 1000.0


def pose_to_wire(x_m: float, y_m: float, yaw_rad: float) -> Tuple[int, int, int]:
    """SetPose: x, y in 0.1 mm, yaw in 0.01 degree."""
    return (int(round(x_m * 10000.0)), int(round(y_m * 10000.0)),
            int(round(math.degrees(yaw_rad) * 100.0)))


def count_len_nm(wheel_diameter_m: float, counts_per_rev: float) -> int:
    """Wheel travel per encoder count in nanometres (CONFIG count_len)."""
    return int(round(math.pi * wheel_diameter_m / counts_per_rev * 1e9))


# --- telemetry -> ROS values -----------------------------------------------------

def yaw_rad(t: FastTelemetry) -> float:
    return math.radians(t.yaw / 100.0)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


@dataclass(frozen=True)
class OdomValues:
    x: float            # m
    y: float            # m
    yaw: float          # rad
    vx: float           # m/s
    wz: float           # rad/s


def odom_values(t: FastTelemetry, track_width_m: float) -> OdomValues:
    vl = t.vel_l / 1000.0
    vr = t.vel_r / 1000.0
    return OdomValues(x=t.x / 10000.0, y=t.y / 10000.0, yaw=yaw_rad(t),
                      vx=(vl + vr) / 2.0, wz=(vr - vl) / track_width_m)


def imu_values(t: FastTelemetry) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """(angular velocity rad/s, linear acceleration m/s^2), x, y, z."""
    gyro = tuple(c * GYRO_RAD_S_PER_COUNT for c in t.gyro)
    accel = tuple(c * ACCEL_M_S2_PER_COUNT for c in t.accel)
    return gyro, accel  # type: ignore[return-value]


@dataclass(frozen=True)
class JointValues:
    positions: Tuple[float, float]    # rad (left, right)
    velocities: Tuple[float, float]   # rad/s


def joint_values(t: FastTelemetry, wheel_diameter_m: float,
                 counts_per_rev: float) -> JointValues:
    radius = wheel_diameter_m / 2.0
    k = 2.0 * math.pi / counts_per_rev
    return JointValues(
        positions=(t.enc_l * k, t.enc_r * k),
        velocities=(t.vel_l / 1000.0 / radius, t.vel_r / 1000.0 / radius))


@dataclass(frozen=True)
class EncoderValues:
    left_count: int
    right_count: int
    left_velocity: float     # m/s
    right_velocity: float
    left_reference: float
    right_reference: float


def encoder_values(t: FastTelemetry) -> EncoderValues:
    return EncoderValues(t.enc_l, t.enc_r, t.vel_l / 1000.0, t.vel_r / 1000.0,
                         t.ref_l / 1000.0, t.ref_r / 1000.0)


def battery_volts(s: SlowTelemetry) -> float:
    return s.battery_mv / 1000.0


def buttons_list(s: SlowTelemetry) -> list:
    """[A, B, C], each 0 or 1."""
    return [(s.buttons >> i) & 1 for i in range(3)]


def estop_latched(t: FastTelemetry) -> bool:
    return bool(t.flags & FastFlag.ESTOP_LATCHED)


@dataclass(frozen=True)
class BumpEvent:
    kind: int           # KIND_IMPACT or KIND_SKID
    count: int          # cumulative
    peak: int           # raw counts


class BumpTracker:
    """Turns the cumulative impact/skid counters of TLM_SLOW into one event per
    increase. The first frame only sets the baseline (events from before this
    node started are not replayed); a counter that goes down means the 32U4
    rebooted and re-baselines."""

    def __init__(self) -> None:
        self._impact: Optional[int] = None
        self._skid: Optional[int] = None

    def update(self, s: SlowTelemetry) -> list:
        events = []
        if self._impact is not None and s.impact_count > self._impact:
            events.append(BumpEvent(KIND_IMPACT, s.impact_count, s.impact_peak))
        if self._skid is not None and s.skid_count > self._skid:
            events.append(BumpEvent(KIND_SKID, s.skid_count, s.skid_peak))
        self._impact = s.impact_count
        self._skid = s.skid_count
        return events
