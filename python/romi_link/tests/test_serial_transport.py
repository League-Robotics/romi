import pytest

from romi_link.transport import SerialMessageTransport
from romi_proto.messages import Stop, TextLine


class FakeSerial:
    instances = []

    def __init__(self, port, baud, timeout=None):
        self.port, self.baud, self.timeout = port, baud, timeout
        self.written = b""
        self.rx = b""
        self.is_open = True
        FakeSerial.instances.append(self)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data, self.rx = self.rx[:n], self.rx[n:]
        return data

    def write(self, data):
        self.written += data

    def close(self):
        self.is_open = False


class FakeParser:
    crc_errors = 2

    def feed(self, data):
        return [TextLine(data.decode().strip())]


def make(baud=250000):
    FakeSerial.instances.clear()
    return SerialMessageTransport(
        "uart", "/dev/x", baud, serial_factory=FakeSerial,
        encode=lambda m, seq: bytes([seq]) + type(m).__name__.encode() + b"\x00",
        parser_factory=FakeParser)


def test_open_uses_requested_baud():
    t = make(250000)
    t.open()
    assert FakeSerial.instances[0].baud == 250000 and t.is_open
    t.close()
    assert not t.is_open


def test_refuses_1200_baud():
    with pytest.raises(ValueError):
        SerialMessageTransport("usb", "/dev/x", 1200)


def test_send_text_and_frame_and_poll():
    t = make()
    t.open()
    ser = FakeSerial.instances[0]
    t.send_text("HELLO")
    t.send_frame(Stop(), 7)
    assert ser.written == b"HELLO\n" + b"\x07Stop\x00"
    assert t.poll(0.01) == []
    ser.rx = b"DEVICE:ROMI:robot:a:00000001\n"
    assert t.poll(0.01) == [TextLine("DEVICE:ROMI:robot:a:00000001")]
    assert t.crc_errors == 2


def test_write_when_closed_raises():
    t = make()
    with pytest.raises(OSError):
        t.send_text("HELLO")
