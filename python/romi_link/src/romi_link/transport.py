"""``SerialMessageTransport``: one pyserial port seen as a ``MessageTransport``.

Thin glue between pyserial and the ``romi_proto`` codec/stream parser (spec
14.1). The codec and serial factory are injectable so the class is unit-tested
with fakes; the real byte-level proof is ticket 015.

The port is never opened at 1200 baud (spec 3.4): that drops the 32U4 into its
bootloader.
"""
from __future__ import annotations

from typing import Any, Callable, List, Optional

from romi_proto.messages import Message
from romi_link.api import Incoming

BOOTLOADER_BAUD = 1200

__all__ = ["SerialMessageTransport", "BOOTLOADER_BAUD"]


class SerialMessageTransport:
    """``MessageTransport`` over a serial port.

    ``encode`` is ``encode_frame(message, seq) -> bytes`` and ``parser_factory``
    builds a stream parser (``feed(bytes) -> list``, ``crc_errors`` attribute);
    both default to ``romi_proto`` (imported lazily so this module imports
    before the codec exists). ``serial_factory`` defaults to ``serial.Serial``.
    """

    def __init__(
        self,
        name: str,
        port: str,
        baud: int,
        *,
        serial_factory: Optional[Callable[..., Any]] = None,
        encode: Optional[Callable[[Message, int], bytes]] = None,
        parser_factory: Optional[Callable[[], Any]] = None,
    ) -> None:
        if baud == BOOTLOADER_BAUD:
            raise ValueError("refusing to open a port at 1200 baud (bootloader reset)")
        self.name = name
        self.port = port
        self.baud = baud
        self._serial_factory = serial_factory
        self._encode = encode
        self._parser_factory = parser_factory
        self._serial: Any = None
        self._parser: Any = None
        self._crc_base = 0  # errors counted by parsers discarded on reopen

    def open(self) -> None:
        if self._serial is not None:
            return
        if self._serial_factory is None:
            import serial  # pyserial
            self._serial_factory = serial.Serial
        if self._encode is None or self._parser_factory is None:
            from romi_proto import codec, stream  # ticket 002
            if self._encode is None:
                self._encode = codec.encode_frame
            if self._parser_factory is None:
                self._parser_factory = stream.StreamParser
        if self._parser is not None:
            self._crc_base += getattr(self._parser, "crc_errors", 0)
        self._parser = self._parser_factory()
        self._serial = self._serial_factory(self.port, self.baud, timeout=0)

    def close(self) -> None:
        ser, self._serial = self._serial, None
        if ser is not None:
            try:
                ser.close()
            except Exception:  # closing a vanished device must not raise
                pass

    @property
    def is_open(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", True))

    def send_text(self, line: str) -> None:
        self._write(line.encode("ascii") + b"\n")

    def send_frame(self, message: Message, seq: int) -> None:
        assert self._encode is not None
        self._write(self._encode(message, seq))

    def poll(self, timeout: float) -> List[Incoming]:
        ser = self._serial
        if ser is None:
            return []
        ser.timeout = timeout
        data = ser.read(1)
        if data:
            waiting = getattr(ser, "in_waiting", 0)
            if waiting:
                data += ser.read(waiting)
        if not data:
            return []
        return list(self._parser.feed(data))

    @property
    def crc_errors(self) -> int:
        return self._crc_base + (getattr(self._parser, "crc_errors", 0) if self._parser else 0)

    def _write(self, data: bytes) -> None:
        if self._serial is None:
            raise OSError("port not open")
        self._serial.write(data)
