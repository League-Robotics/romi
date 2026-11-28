"""decode_cli on a capture file and on a pty; never a 1200 baud open."""
import os
import subprocess
import sys
import time

import pytest

from romi_proto import decode_cli, messages as m
from romi_proto.codec import encode_frame

CAPTURE = (b"HELLO\n" + b"DEVICE:ROMI:robot:romi-one:deadbeef\n"
           + encode_frame(m.Jog(100, -100, 0, 200, 0), 5)
           + b"\x01\x02\x03\x00"
           + encode_frame(m.Ack(status=2), 5))


def test_capture_file(tmp_path, capsys):
    f = tmp_path / "cap.bin"
    f.write_bytes(CAPTURE)
    assert decode_cli.main([str(f)]) == 0
    out = capsys.readouterr().out
    assert "TEXT HELLO" in out
    assert "TEXT DEVICE:ROMI:robot:romi-one:deadbeef" in out
    assert "FRAME JOG seq=5 crc=ok vl=100 vr=-100 s=0 time=200 flags=0" in out
    assert "DROPPED 1 bad frame" in out
    assert "FRAME ACK seq=5 crc=ok status=2" in out
    assert "crc_errors=1" in out


def test_module_entry_point(tmp_path):
    f = tmp_path / "cap.bin"
    f.write_bytes(CAPTURE)
    r = subprocess.run([sys.executable, "-m", "romi_proto.decode_cli", str(f)],
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0 and "FRAME ACK" in r.stdout


def test_refuses_1200_baud(tmp_path):
    if not hasattr(os, "openpty"):
        pytest.skip("no pty")
    master, slave = os.openpty()
    try:
        with pytest.raises(SystemExit):
            decode_cli.main([os.ttyname(slave), "--baud", "1200"])
    finally:
        os.close(master)
        os.close(slave)


def test_pty(capsys):
    if not hasattr(os, "openpty"):
        pytest.skip("no pty")
    master, slave = os.openpty()
    path = os.ttyname(slave)
    proc = subprocess.Popen([sys.executable, "-m", "romi_proto.decode_cli", path],
                            stdout=subprocess.PIPE, text=True)
    try:
        time.sleep(1.0)  # let the tool open and set raw mode
        os.write(master, CAPTURE)
        deadline = time.time() + 10
        lines = []
        while time.time() < deadline and not any("FRAME ACK" in l for l in lines):
            lines.append(proc.stdout.readline())
        assert any("FRAME JOG" in l for l in lines)
        assert any("FRAME ACK" in l for l in lines)
    finally:
        proc.kill()
        proc.wait()
        os.close(master)
        os.close(slave)


def test_format_item_text_and_frame():
    from romi_proto.messages import Frame, TextLine
    assert decode_cli.format_item(TextLine("HELLO")) == "TEXT HELLO"
    s = decode_cli.format_item(Frame(3, m.Stop()))
    assert s.startswith("FRAME STOP seq=3 crc=ok")
