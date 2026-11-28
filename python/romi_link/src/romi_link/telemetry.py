"""Decoded telemetry objects delivered by the link client.

CONTRACT FILE (sprint 001, ticket 001). Frozen.

All numeric fields keep the WIRE units of spec 14 (mm, mm/s, 0.1 mm, 0.01
degree, raw IMU counts, mV). Conversion to SI and scaling of raw IMU counts
(``romi_fw/hal.h``: gyro 8.75 mdps/count, accel 0.061 mg/count) is done by the
consumer (romi_base ``convert.py``), never here.
"""
from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import Optional, Tuple

from romi_proto.messages import FastFlag, SegDoneFlag, SegReason, Status

# Re-exported for convenience so consumers import flags from one place.
__all__ = [
    "FastFlag", "SegDoneFlag", "SegReason", "Status", "LinkState",
    "FastTelemetry", "SlowTelemetry", "SegDone", "Ack", "DeviceAnnounce",
    "LinkStatus",
]


class LinkState(enum.IntEnum):
    """Values match ``romi_interfaces/msg/RomiStatus`` LINK_* constants."""

    NO_ROBOT = 0         # nothing answered yet / link lost; retrying with backoff
    DISCOVERING = 1      # HELLO sent, waiting for DEVICE:ROMI
    CONFIGURING = 2      # port chosen, CONFIG sent, waiting for its ACK
    CONNECTED = 3        # configured and telemetry flowing
    CONFIG_REJECTED = 4  # CONFIG answered with a non-OK status; driving refused


@dataclass(frozen=True)
class FastTelemetry:
    """One TLM_FAST frame (50 Hz)."""

    rx_time: float        # host monotonic seconds when the frame was decoded
    report_seq: int       # 32U4 report counter (the frame's seq byte)
    t_ms: int             # ms since boot (wire field ``t``)
    ack_seq: int          # last command seq the 32U4 processed
    ack_status: int       # Status of that command
    seg_id: int           # segment in progress (= seq of its SEG), 0 none
    queue: int            # queued segments including the current one
    flags: int            # FastFlag bits
    enc_l: int            # accumulated encoder counts
    enc_r: int
    vel_l: int            # measured mm/s
    vel_r: int
    ref_l: int            # commanded reference mm/s
    ref_r: int
    yaw: int              # 0.01 deg, CCW+, not wrapped
    x: int                # 0.1 mm
    y: int                # 0.1 mm
    gyro: Tuple[int, int, int]    # raw counts
    accel: Tuple[int, int, int]   # raw counts

    def has_flag(self, flag: FastFlag) -> bool:
        return bool(self.flags & flag)


@dataclass(frozen=True)
class SlowTelemetry:
    """One TLM_SLOW frame (about 1 Hz)."""

    rx_time: float
    report_seq: int
    battery_mv: int
    buttons: int          # bit 0 A, bit 1 B, bit 2 C
    crc_errors: int
    rx_overruns: int
    i2c_errors: int
    loop_overruns: int
    impact_count: int
    impact_peak: int      # raw accel counts
    skid_count: int
    skid_peak: int        # raw gyro counts
    uptime_s: int


@dataclass(frozen=True)
class SegDone:
    """A SEG_DONE report. ``inferred`` is True when the client synthesised it
    from ``seg_id``/``queue`` in the fast frame because the real one was lost
    (spec 14.4); the reason is then ``SegReason.DONE``."""

    rx_time: float
    seg_id: int
    reason: int           # SegReason
    flags: int            # SegDoneFlag bits
    time_diff_ms: int     # actual minus advisory duration
    overshoot: int        # 0.1 mm
    inferred: bool = False


@dataclass(frozen=True)
class Ack:
    """Acknowledgement of a command (from an ACK frame, or recovered from the
    fast frame's ``ack_seq``/``ack_status``)."""

    seq: int
    status: int           # Status


@dataclass(frozen=True)
class DeviceAnnounce:
    """Parsed ``DEVICE:<role>:<common_name>:<device_name>:<serial>`` line."""

    role: str             # "ROMI" for this robot
    common_name: str      # "robot"
    name: str             # device name from EEPROM
    serial: str           # uid as 8 hex digits
    port: str = ""        # "usb" or "uart": the port it arrived on


@dataclass(frozen=True)
class LinkStatus:
    """Connection status, delivered through ``LinkClient.on_status`` whenever
    something in it changes."""

    state: LinkState
    port: str = ""                          # chosen link, "usb"/"uart", or ""
    device: Optional[DeviceAnnounce] = None
    lost_frames: int = 0                    # from report-seq gaps
    detail: str = ""                        # human-readable, for logs
