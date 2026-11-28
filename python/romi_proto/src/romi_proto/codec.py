"""Frame codec: pack/unpack payloads, encode/decode frames (spec 14.1).

No ROS or hardware imports.
"""
from __future__ import annotations

import dataclasses
import struct
from typing import Dict, Tuple

from . import messages as m
from .cobs import CobsError, cobs_decode, cobs_encode
from .crc import crc16
from .messages import Frame


class FrameError(ValueError):
    """A frame could not be encoded or decoded."""


# Wire layout per message class: struct format (little endian, packed).
# Array fields (gyro, accel) are flattened into the format.
_FORMATS: Dict[int, str] = {
    m.MsgType.JOG: "<hhIHB",
    m.MsgType.SEG: "<hhIHB",
    m.MsgType.STOP: "<",
    m.MsgType.ESTOP: "<",
    m.MsgType.ESTOP_CLEAR: "<",
    m.MsgType.CONFIG: "<HIIBB",
    m.MsgType.SET_POSE: "<iii",
    m.MsgType.SET_LEDS: "<BB",
    m.MsgType.ACK: "<B",
    m.MsgType.TLM_FAST: "<IBBBBHiihhhhiii3h3h",
    m.MsgType.TLM_SLOW: "<HBHHHHBhBhI",
    m.MsgType.SEG_DONE: "<BBBhH",
}
_STRUCTS: Dict[int, struct.Struct] = {
    t: struct.Struct(f.replace("3h", "hhh")) for t, f in _FORMATS.items()
}
_ARRAY_FIELDS = {"gyro", "accel"}


def _field_names(cls) -> Tuple[str, ...]:
    return tuple(f.name for f in dataclasses.fields(cls))


def pack(msg) -> bytes:
    """Payload bytes only (no type, seq or CRC)."""
    t = int(msg.TYPE)
    try:
        if t == m.MsgType.SET_IDENTITY:
            name = msg.name.encode("ascii") if isinstance(msg.name, str) else bytes(msg.name)
            if len(name) > m.MAX_NAME:
                raise FrameError("name longer than %d bytes" % m.MAX_NAME)
            return struct.pack("<IB", msg.uid, len(name)) + name
        st = _STRUCTS[t]
        values = []
        for f in _field_names(type(msg)):
            v = getattr(msg, f)
            if f in _ARRAY_FIELDS:
                values.extend(v)
            else:
                values.append(v)
        return st.pack(*values)
    except (struct.error, UnicodeEncodeError, KeyError) as e:
        raise FrameError("cannot pack %s: %s" % (type(msg).__name__, e)) from e


def unpack(msg_type: int, payload: bytes):
    """Inverse of :func:`pack`; the payload length must match exactly."""
    cls = m.MESSAGE_TYPES.get(msg_type)
    if cls is None:
        raise FrameError("unknown frame type 0x%02x" % msg_type)
    if msg_type == m.MsgType.SET_IDENTITY:
        if len(payload) < 5:
            raise FrameError("SET_IDENTITY payload too short")
        uid, n = struct.unpack_from("<IB", payload)
        if n > m.MAX_NAME or len(payload) != 5 + n:
            raise FrameError("SET_IDENTITY length mismatch")
        try:
            return cls(uid=uid, name=payload[5:].decode("ascii"))
        except UnicodeDecodeError as e:
            raise FrameError("SET_IDENTITY name not ASCII") from e
    st = _STRUCTS[msg_type]
    if len(payload) != st.size:
        raise FrameError("%s payload is %d bytes, expected %d"
                         % (cls.__name__, len(payload), st.size))
    vals = list(st.unpack(payload))
    kwargs = {}
    i = 0
    for f in _field_names(cls):
        if f in _ARRAY_FIELDS:
            kwargs[f] = tuple(vals[i:i + 3])
            i += 3
        else:
            kwargs[f] = vals[i]
            i += 1
    return cls(**kwargs)


def encode_frame(msg, seq: int) -> bytes:
    """type, seq, payload, CRC (LE), COBS, trailing 0x00."""
    if not 0 <= seq <= 255:
        raise FrameError("seq out of range: %r" % (seq,))
    payload = pack(msg)
    if len(payload) > m.MAX_PAYLOAD:
        raise FrameError("payload too long")
    raw = bytes([int(msg.TYPE), seq]) + payload
    raw += struct.pack("<H", crc16(raw))
    return cobs_encode(raw) + b"\x00"


def decode_frame(encoded: bytes) -> Frame:
    """Decode ONE frame given the COBS bytes without the delimiter."""
    if len(encoded) + 1 > m.MAX_ENCODED_FRAME:
        raise FrameError("encoded frame too long")
    try:
        raw = cobs_decode(bytes(encoded))
    except CobsError as e:
        raise FrameError("bad COBS: %s" % e) from e
    if len(raw) < 4 or len(raw) > m.MAX_FRAME:
        raise FrameError("bad frame length %d" % len(raw))
    (crc,) = struct.unpack_from("<H", raw, len(raw) - 2)
    if crc != crc16(raw[:-2]):
        raise FrameError("CRC mismatch")
    return Frame(seq=raw[1], message=unpack(raw[0], raw[2:-2]))
