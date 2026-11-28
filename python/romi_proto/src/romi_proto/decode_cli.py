"""``python -m romi_proto.decode_cli <port|file>``: print frames and text lines.

Reads a capture file (or ``-`` for stdin) or a serial device / pty, feeds the
bytes through the stream parser and prints one line per frame or text line.
Never opens a serial port at 1200 baud (that resets the 32U4 into its
bootloader); the default is 115200 and 1200 is refused.
"""
from __future__ import annotations

import argparse
import dataclasses
import os
import stat
import sys
from typing import Iterator, List, Optional, TextIO

from . import messages as m
from .messages import Frame, TextLine
from .stream import StreamParser


def format_item(item) -> str:
    if isinstance(item, TextLine):
        return "TEXT %s" % item.text
    msg = item.message
    name = type(msg).__name__
    fields = []
    for f in dataclasses.fields(msg):
        v = getattr(msg, f.name)
        if f.name == "flags" and name == "TlmFast":
            v = "0x%04x" % v
        fields.append("%s=%s" % (f.name, v))
    tname = m.MsgType(int(msg.TYPE)).name
    return "FRAME %s seq=%d crc=ok %s" % (tname, item.seq, " ".join(fields))


def _chunks(src: str, baud: int) -> Iterator[bytes]:
    if src == "-":
        while True:
            c = os.read(sys.stdin.fileno(), 4096)
            if not c:
                return
            yield c
        return
    mode = os.stat(src).st_mode
    if stat.S_ISREG(mode):
        with open(src, "rb") as f:
            while True:
                c = f.read(4096)
                if not c:
                    return
                yield c
    else:  # tty / pty / fifo: read raw, no baud change needed for a pty
        if baud == 1200:
            raise SystemExit("refusing to open a port at 1200 baud (bootloader reset)")
        try:
            import termios
            fd = os.open(src, os.O_RDONLY | os.O_NOCTTY)
            try:
                attrs = termios.tcgetattr(fd)
                import tty
                tty.setraw(fd)
                speed = getattr(termios, "B%d" % baud, None)
                if speed is not None:
                    attrs = termios.tcgetattr(fd)
                    attrs[4] = attrs[5] = speed
                    termios.tcsetattr(fd, termios.TCSANOW, attrs)
            except termios.error:
                pass  # not a tty (fifo) or unsupported speed: read as is
        except ImportError:
            fd = os.open(src, os.O_RDONLY)
        try:
            while True:
                c = os.read(fd, 4096)
                if not c:
                    return
                yield c
        finally:
            os.close(fd)


def run(src: str, out: TextIO, baud: int = m.USB_BAUD) -> StreamParser:
    parser = StreamParser()
    for chunk in _chunks(src, baud):
        before = parser.crc_errors
        for item in parser.feed(chunk):
            print(format_item(item), file=out, flush=True)
        if parser.crc_errors != before:
            print("DROPPED %d bad frame(s) (crc/format)" % (parser.crc_errors - before),
                  file=out, flush=True)
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="romi_proto.decode_cli", description=__doc__)
    ap.add_argument("source", help="capture file, serial port / pty, or - for stdin")
    ap.add_argument("--baud", type=int, default=m.USB_BAUD)
    args = ap.parse_args(argv)
    try:
        p = run(args.source, sys.stdout, args.baud)
    except KeyboardInterrupt:
        return 0
    print("# crc_errors=%d overruns=%d" % (p.crc_errors, p.overruns))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
