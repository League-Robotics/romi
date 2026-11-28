"""The real-time romi_sim process runs the real firmware core (ticket 011):
HELLO -> DEVICE line on both ptys, CONFIG, a SEG executes, telemetry flows."""
import time

from romi_proto import messages as m
from romi_proto.codec import encode_frame
from romi_proto.stream import StreamParser


class Host:
    """A minimal Pi: one pty, the Python codec, one command at a time."""

    def __init__(self, port):
        self.port = port
        self.parser = StreamParser()
        self.items = []
        self.seq = 0

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = self.port.read(4096, 0.02)
            if data:
                self.items.extend(self.parser.feed(data))

    def send_text(self, text):
        self.port.write(text.encode() + b"\n")

    def hello(self):
        self.send_text("HELLO")
        self.seq = 0

    def lines(self):
        return [i.text for i in self.items if isinstance(i, m.TextLine)]

    def frames(self, cls):
        return [i for i in self.items if isinstance(i, m.Frame) and isinstance(i.message, cls)]

    def command(self, msg, timeout=2.0):
        self.seq = 1 if self.seq >= 255 else self.seq + 1
        wire = encode_frame(msg, self.seq)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.port.write(wire)
            self.pump(0.1)
            for f in self.frames(m.Ack):
                if f.seq == self.seq:
                    return f.message.status
        raise AssertionError(f"no ACK for {msg}")


def test_hello_gets_a_device_line_on_each_port(romi_sim):
    for which in ("usb", "uart"):
        host = Host(romi_sim.open_port(which))
        host.hello()
        host.pump(1.0)
        device = [l for l in host.lines() if l.startswith("DEVICE:ROMI:robot:")]
        assert device, f"no DEVICE line on {which}: {host.lines()}"
        parts = device[-1].split(":")
        assert len(parts) == 5 and len(parts[4]) == 8


def test_config_seg_and_telemetry_with_the_real_firmware(romi_sim):
    host = Host(romi_sim.open_port("usb"))
    host.hello()
    host.pump(0.3)
    assert host.command(m.Config(1000, 141000, 152714, 20, 50)) == m.Status.OK
    host.pump(1.0)   # gyro bias calibration
    fast = host.frames(m.TlmFast)
    assert len(fast) >= 30   # ~50 Hz
    assert fast[-1].message.flags & m.FastFlag.CONFIGURED
    assert not fast[-1].message.flags & m.FastFlag.GYRO_CALIBRATING
    # 0 -> 200 mm/s, cruise, back to zero: 50 + 100 + 50 mm per wheel.
    for seg in (m.Seg(200, 200, 1000, 500), m.Seg(200, 200, 2000, 500), m.Seg(0, 0, 1000, 500)):
        assert host.command(seg) == m.Status.OK
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline and len(host.frames(m.SegDone)) < 3:
        host.pump(0.1)
    done = host.frames(m.SegDone)
    assert len(done) == 3
    assert all(d.message.reason == m.SegReason.DONE for d in done)
    host.pump(0.5)
    st = romi_sim.state()
    assert abs(st["x"] - 0.200) < 0.02, st
    last = host.frames(m.TlmFast)[-1].message
    assert abs(last.x / 10000.0 - st["x"]) < 0.02
