"""Message dataclasses for every frame of the Romi wire protocol (spec 14).

CONTRACT FILE (sprint 001, ticket 001). Frozen: changes go through a ticket
exception. Mirror of ``firmware/core/include/romi_fw/messages.h`` and
``protocol/protocol.json`` (ticket 002 adds a drift test).

Units (wire units, spec 14.3): velocities mm/s; ``s``, ``x``, ``y`` in 0.1 mm;
``time`` in ms; ``yaw`` in 0.01 degree, counter-clockwise positive, not
wrapped; ``wheel_accel`` mm/s^2; ``track_width`` micrometres; ``count_len``
nanometres of wheel travel per encoder count; ``tlm_period`` ms;
``timeout_margin`` percent of the advisory time.

Codec API (ticket 002 implements it in new modules, so that ticket 007 can
code against it now):

* ``romi_proto.codec.encode_frame(msg, seq) -> bytes``: type, seq, payload,
  CRC, COBS, trailing 0x00.
* ``romi_proto.codec.decode_frame(encoded: bytes) -> Frame``: encoded bytes
  without the delimiter; raises ``romi_proto.codec.FrameError`` on failure.
* ``romi_proto.stream.StreamParser().feed(data: bytes) -> list[Frame | TextLine]``
  with counters ``crc_errors`` and ``overruns``.

``Frame.seq`` is the wire sequence byte: the Pi's command number 1..255, the
echoed number in an ``Ack``, or the 32U4's report counter in ``TlmFast``,
``TlmSlow`` and ``SegDone``.
"""
from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import ClassVar, Dict, Tuple, Type, Union

# --- constants (protocol.json "constants") -----------------------------------

MAX_PAYLOAD = 58
MAX_FRAME = 62
MAX_ENCODED_FRAME = 64
SEQ_MIN = 1
SEQ_MAX = 255
CRC_POLY = 0x1021
CRC_INIT = 0xFFFF
UART_BAUD = 250000
#: Baud rate for the USB serial port (DECIDED ticket 001). Never 1200: that
#: drops the 32U4 into its bootloader (spec 3.4).
USB_BAUD = 115200
MAX_NAME = 16
HELLO = "HELLO"
DEVICE_PREFIX = "DEVICE:"

# --- enums (protocol.json "status_codes", "flag_bits", "seg_reasons") --------


class MsgType(enum.IntEnum):
    JOG = 0x01
    SEG = 0x02
    STOP = 0x03
    ESTOP = 0x04
    ESTOP_CLEAR = 0x05
    CONFIG = 0x10
    SET_IDENTITY = 0x11
    SET_POSE = 0x12
    SET_LEDS = 0x20
    ACK = 0x80
    TLM_FAST = 0x81
    TLM_SLOW = 0x82
    SEG_DONE = 0x83


class Status(enum.IntEnum):
    OK = 0
    QUEUE_FULL = 2
    REST_TO_REST = 3
    REVERSAL = 4
    ESTOPPED = 5
    NOT_CONFIGURED = 6
    UNKNOWN_TYPE = 7
    BAD_ARGUMENT = 8


class FastFlag(enum.IntFlag):
    """TLM_FAST ``flags`` bits."""

    ESTOP_LATCHED = 1 << 0
    MOVING = 1 << 1
    ACCEL_LIMITED = 1 << 2
    SATURATED = 1 << 3
    IMPACT = 1 << 4
    SKID = 1 << 5
    GYRO_CALIBRATING = 1 << 6
    CONFIGURED = 1 << 7
    JOG_ACTIVE = 1 << 8
    IMU_FAULT = 1 << 9
    LOW_BATTERY = 1 << 10


class SegReason(enum.IntEnum):
    DONE = 0
    REPLACED = 1
    TIMEOUT = 2
    STOPPED = 3
    ESTOP = 4
    EXPIRED = 5  # jog expired


class SegDoneFlag(enum.IntFlag):
    """SEG_DONE ``flags`` bits (DECIDED in ticket 001)."""

    ACCEL_LIMITED = 1 << 0
    OVERSHOOT = 1 << 1
    SATURATED = 1 << 2


#: JOG/SEG ``flags``: SEG only, set = replace the queue, clear = chain.
MOTION_FLAG_REPLACE = 0x01

# --- commands, Pi to 32U4 (spec 14.3) ---------------------------------------


@dataclass(frozen=True)
class Jog:
    TYPE: ClassVar[int] = MsgType.JOG
    vl: int
    vr: int
    s: int
    time: int
    flags: int = 0


@dataclass(frozen=True)
class Seg:
    TYPE: ClassVar[int] = MsgType.SEG
    vl: int
    vr: int
    s: int
    time: int
    flags: int = 0

    @property
    def replace(self) -> bool:
        return bool(self.flags & MOTION_FLAG_REPLACE)


@dataclass(frozen=True)
class Stop:
    TYPE: ClassVar[int] = MsgType.STOP


@dataclass(frozen=True)
class Estop:
    TYPE: ClassVar[int] = MsgType.ESTOP


@dataclass(frozen=True)
class EstopClear:
    TYPE: ClassVar[int] = MsgType.ESTOP_CLEAR


@dataclass(frozen=True)
class Config:
    TYPE: ClassVar[int] = MsgType.CONFIG
    wheel_accel: int
    track_width: int
    count_len: int
    tlm_period: int
    timeout_margin: int


@dataclass(frozen=True)
class SetIdentity:
    """``name`` is at most MAX_NAME bytes of ASCII; the wire length byte
    (``name_len``) is derived from it."""

    TYPE: ClassVar[int] = MsgType.SET_IDENTITY
    uid: int
    name: str


@dataclass(frozen=True)
class SetPose:
    TYPE: ClassVar[int] = MsgType.SET_POSE
    x: int
    y: int
    yaw: int


@dataclass(frozen=True)
class SetLeds:
    TYPE: ClassVar[int] = MsgType.SET_LEDS
    mask: int
    values: int


# --- reports, 32U4 to Pi (spec 14.4) ----------------------------------------


@dataclass(frozen=True)
class Ack:
    TYPE: ClassVar[int] = MsgType.ACK
    status: int


@dataclass(frozen=True)
class TlmFast:
    TYPE: ClassVar[int] = MsgType.TLM_FAST
    t: int
    ack_seq: int
    ack_status: int
    seg_id: int
    queue: int
    flags: int
    enc_l: int
    enc_r: int
    vel_l: int
    vel_r: int
    ref_l: int
    ref_r: int
    yaw: int
    x: int
    y: int
    gyro: Tuple[int, int, int]
    accel: Tuple[int, int, int]


@dataclass(frozen=True)
class TlmSlow:
    TYPE: ClassVar[int] = MsgType.TLM_SLOW
    battery_mv: int
    buttons: int
    crc_errors: int
    rx_overruns: int
    i2c_errors: int
    loop_overruns: int
    impact_count: int
    impact_peak: int
    skid_count: int
    skid_peak: int
    uptime_s: int


@dataclass(frozen=True)
class SegDone:
    TYPE: ClassVar[int] = MsgType.SEG_DONE
    seg_id: int
    reason: int
    flags: int
    time_diff: int
    overshoot: int


Command = Union[Jog, Seg, Stop, Estop, EstopClear, Config, SetIdentity, SetPose, SetLeds]
Report = Union[Ack, TlmFast, TlmSlow, SegDone]
Message = Union[Command, Report]

#: frame type byte -> dataclass.
MESSAGE_TYPES: Dict[int, Type] = {
    cls.TYPE: cls
    for cls in (Jog, Seg, Stop, Estop, EstopClear, Config, SetIdentity, SetPose,
                SetLeds, Ack, TlmFast, TlmSlow, SegDone)
}

# --- what a receiver yields --------------------------------------------------


@dataclass(frozen=True)
class Frame:
    """One decoded frame: the wire sequence byte and the message."""

    seq: int
    message: Message


@dataclass(frozen=True)
class TextLine:
    """A text line that shared the stream (``HELLO`` or ``DEVICE:...``),
    without its terminator."""

    text: str


Incoming = Union[Frame, TextLine]
