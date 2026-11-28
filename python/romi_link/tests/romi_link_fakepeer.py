"""A scripted fake 32U4 behind the ``MessageTransport`` interface.

Implements the 32U4 side of spec 14.2 closely enough to exercise the link
client: HELLO/DEVICE, stop-and-wait dedupe on the last processed seq (repeats
are re-acknowledged, not re-processed), CONFIG gating, fast telemetry that
repeats the last ack, and a single report counter. Knobs inject the faults the
client must survive: dropped, delayed, duplicated and reordered replies.
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

from romi_proto.messages import (
    Ack, Config, Frame, Jog, Message, Seg, SegDone, SetIdentity, Status, TextLine,
    TlmFast, TlmSlow,
)


class FakePeer:
    def __init__(self, name: str = "usb", *, role: str = "ROMI",
                 device_name: str = "romi-1", uid: int = 0x1234ABCD,
                 answers_hello: bool = True) -> None:
        self.name = name
        self.role = role
        self.device_name = device_name
        self.uid = uid
        self.answers_hello = answers_hello
        self._open = False
        self._lock = threading.Lock()
        self.crc_errors = 0
        # protocol state
        self.last_seq = 0
        self.last_status = Status.OK
        self.configured = False
        self.report_seq = 0
        # what the client sent
        self.texts: List[str] = []
        self.hello_times: List[float] = []
        self.received: List[Tuple[int, Message]] = []   # every frame, incl. resends
        self.processed: List[Tuple[int, Message]] = []  # first time per seq only
        self.open_count = 0
        # fault injection
        self.config_status = Status.OK
        self.status_for: Callable[[Message], int] = lambda m: Status.OK
        self.drop_acks = 0           # drop the next N ACK frames
        self.ack_delay = 0.0
        self.duplicate_acks = False
        self.reorder_acks = False    # hold one ack until the next, deliver swapped
        self.auto_tlm_period: Optional[float] = None
        self.tlm_fields: Dict[str, int] = {}
        self.silent = False          # stop sending anything (dead link)
        self.fail_open = False
        self._out: List[Tuple[float, object]] = []
        self._held: Optional[object] = None
        self._next_tlm = 0.0

    # -- MessageTransport -----------------------------------------------------

    def open(self) -> None:
        if self.fail_open:
            raise OSError("no such port")
        self._open = True
        self.open_count += 1
        self._next_tlm = time.monotonic()

    def close(self) -> None:
        self._open = False

    @property
    def is_open(self) -> bool:
        return self._open

    def send_text(self, line: str) -> None:
        with self._lock:
            self.texts.append(line)
            if line == "HELLO":
                self.hello_times.append(time.monotonic())
                self.last_seq = 0
                self.configured = False
                if self.answers_hello:
                    self._push(TextLine(self.device_line()))

    def send_frame(self, message: Message, seq: int) -> None:
        with self._lock:
            self.received.append((seq, message))
            if isinstance(message, Jog):
                self.last_seq, self.last_status = seq, Status.OK
                self.processed.append((seq, message))
                return
            if seq != self.last_seq:
                self.processed.append((seq, message))
                self.last_seq = seq
                self.last_status = self._process(message)
            self._ack(seq, self.last_status)

    def poll(self, timeout: float) -> List[object]:
        end = time.monotonic() + timeout
        while True:
            now = time.monotonic()
            with self._lock:
                self._maybe_tlm(now)
                due = [it for t, it in self._out if t <= now]
                if due:
                    self._out = [(t, it) for t, it in self._out if t > now]
                    return due
            if now >= end:
                return []
            time.sleep(min(0.002, end - now))

    # -- peer behaviour -------------------------------------------------------

    def device_line(self) -> str:
        return f"DEVICE:{self.role}:robot:{self.device_name}:{self.uid:08x}"

    def _process(self, message: Message) -> int:
        if isinstance(message, Config):
            self.configured = self.config_status == Status.OK
            return int(self.config_status)
        if isinstance(message, SetIdentity):
            self.uid, self.device_name = message.uid, message.name
            return int(Status.OK)
        if not self.configured and isinstance(message, Seg):
            return int(Status.NOT_CONFIGURED)
        return int(self.status_for(message))

    def _push(self, item: object, delay: float = 0.0) -> None:
        if self.silent:
            return
        self._out.append((time.monotonic() + delay, item))

    def _ack(self, seq: int, status: int) -> None:
        if self.drop_acks > 0:
            self.drop_acks -= 1
            return
        frame = self._report(Ack(status), seq=seq)
        if self.reorder_acks:
            if self._held is None:
                self._held = frame
                return
            held, self._held = self._held, None
            self._push(frame)
            self._push(held)
            return
        self._push(frame, self.ack_delay)
        if self.duplicate_acks:
            self._push(frame, self.ack_delay)

    def _report(self, msg: Message, seq: Optional[int] = None) -> Frame:
        if seq is None:
            self.report_seq = (self.report_seq + 1) & 0xFF
            seq = self.report_seq
        return Frame(seq, msg)

    def fast(self, **over) -> Frame:
        f = dict(t=0, ack_seq=self.last_seq, ack_status=int(self.last_status), seg_id=0,
                 queue=0, flags=0, enc_l=0, enc_r=0, vel_l=0, vel_r=0, ref_l=0, ref_r=0,
                 yaw=0, x=0, y=0, gyro=(0, 0, 0), accel=(0, 0, 0))
        f.update(self.tlm_fields)
        f.update(over)
        return self._report(TlmFast(**f))

    def push(self, item: object, delay: float = 0.0) -> None:
        with self._lock:
            self._push(item, delay)

    def push_fast(self, **over) -> None:
        with self._lock:
            self._push(self.fast(**over))

    def skip_report_seqs(self, n: int) -> None:
        """Simulate ``n`` lost report frames."""
        with self._lock:
            self.report_seq = (self.report_seq + n) & 0xFF

    def _maybe_tlm(self, now: float) -> None:
        if self.auto_tlm_period is None or self.silent or not self._open:
            return
        if now >= self._next_tlm:
            self._next_tlm = now + self.auto_tlm_period
            self._out.append((now, self.fast()))

    # -- helpers for assertions -----------------------------------------------

    def frames_of(self, cls) -> List[Tuple[int, Message]]:
        return [(s, m) for s, m in self.received if isinstance(m, cls)]
