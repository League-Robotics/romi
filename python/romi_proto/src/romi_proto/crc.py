"""CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection), spec 14.1."""
from __future__ import annotations

from .messages import CRC_INIT, CRC_POLY


def _make_table() -> tuple:
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ CRC_POLY) if c & 0x8000 else (c << 1)
        table.append(c & 0xFFFF)
    return tuple(table)


_TABLE = _make_table()


def crc16(data: bytes, crc: int = CRC_INIT) -> int:
    """CRC over ``data``; pass the previous result as ``crc`` to continue."""
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _TABLE[((crc >> 8) ^ b) & 0xFF]
    return crc
