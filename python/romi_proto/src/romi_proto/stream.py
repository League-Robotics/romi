"""Stream parser: frames and ``HELLO`` / ``DEVICE:`` text lines (spec 14.1).

Mirrors the C++ ``romi_fw::StreamParser`` byte for byte.
"""
from __future__ import annotations

from typing import List

from . import messages as m
from .codec import FrameError, decode_frame
from .messages import Frame, Incoming, TextLine

_MAX_TEXT = 63


def _is_text(buf: bytearray) -> bool:
    return bytes(buf) == m.HELLO.encode() or bytes(buf).startswith(m.DEVICE_PREFIX.encode())


class StreamParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self._discarding = False
        self.crc_errors = 0
        self.overruns = 0

    def feed(self, data: bytes) -> List[Incoming]:
        out: List[Incoming] = []
        for b in data:
            ev = self._byte(b)
            if ev is not None:
                out.append(ev)
        return out

    def _byte(self, b: int):
        if b == 0:
            buf, self._buf = self._buf, bytearray()
            discarding, self._discarding = self._discarding, False
            if discarding or not buf:
                return None
            try:
                return decode_frame(bytes(buf))
            except FrameError:
                self.crc_errors = (self.crc_errors + 1) & 0xFFFF
                return None
        if self._discarding:
            return None
        if b == 0x0A and _is_text(self._buf):
            line = bytes(self._buf).decode("ascii", "replace")
            self._buf = bytearray()
            return TextLine(line)
        if len(self._buf) >= _MAX_TEXT:
            self._buf = bytearray()
            self._discarding = True
            self.overruns = (self.overruns + 1) & 0xFFFF
            return None
        self._buf.append(b)
        return None
