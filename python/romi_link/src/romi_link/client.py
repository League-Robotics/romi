"""The link client (spec 3.4, 3.5, 14.2; UC-018, UC-019, UC-020).

``RomiLinkClient`` implements :class:`romi_link.api.LinkClient` on the
``MessageTransport`` seam: it sees decoded message objects, never bytes, so its
logic is tested with a scripted fake peer. Pure Python, no ROS.

Behaviour summary
-----------------
* Discovery: ``HELLO`` on each candidate port, use the one that answers
  ``DEVICE:ROMI:...`` (USB preferred), ignore other devices, retry with backoff
  when nothing answers. After choosing, ``HELLO`` is sent again on the chosen
  port so that it is the *latest* ``HELLO`` (spec 3.5: the port that sent the
  latest ``HELLO`` is the active link) and the 32U4 sequence restarts at 0.
* ``CONFIG`` is sent first; a non-OK status gives ``CONFIG_REJECTED``: motion
  (``JOG``/``SEG``) is refused, ``STOP``/``ESTOP``/etc. still go through.
* Reliable commands are stop-and-wait: one in flight, resent with the same seq
  every ``resend_interval_s`` until an ``ACK`` frame, or the fast frame's
  ``ack_seq``/``ack_status``, answers it. The future resolves with the ``Ack``
  whatever its status (a ``QUEUE_FULL`` rejection is the caller's to handle; its
  next command naturally gets a new seq).
* ``JOG`` is fire-and-forget and never resent. It does consume a seq (the 32U4
  drops repeats of the last seq), so a pending jog is held back while a
  reliable command is in flight (a jog in between would make a resend look like
  a new command); only the newest held jog is kept.
* Futures of commands that cannot be delivered because the link is down get a
  ``ConnectionError``; motion refused by ``CONFIG_REJECTED`` resolves with
  ``Ack(0, Status.NOT_CONFIGURED)``.
"""
from __future__ import annotations

import dataclasses
import logging
import queue
import threading
import time
from concurrent.futures import Future
from typing import Callable, Dict, List, Optional, Tuple

from romi_proto.messages import (
    Config, Estop, EstopClear, Frame, Jog, Message, Seg, SetIdentity, SetLeds,
    SetPose, Stop, TextLine, DEVICE_PREFIX, HELLO, SEQ_MAX, SEQ_MIN,
    Ack as AckMsg, SegDone as SegDoneMsg, TlmFast, TlmSlow, Status, SegReason,
)
from romi_link.api import LinkConfig, MessageTransport
from romi_link.telemetry import (
    Ack, DeviceAnnounce, FastTelemetry, LinkState, LinkStatus, SegDone,
    SlowTelemetry,
)
from romi_link.transport import BOOTLOADER_BAUD, SerialMessageTransport

__all__ = ["RomiLinkClient", "create_link_client", "parse_device", "probe_device",
           "next_backoff"]

log = logging.getLogger("romi_link")

ROLE = "ROMI"
#: Fast frames to wait for a real SEG_DONE before inferring one (spec 14.4).
SEG_DONE_GRACE_FRAMES = 3
BACKOFF_CAP_S = 5.0


def parse_device(text: str, port: str = "") -> Optional[DeviceAnnounce]:
    """Parse ``DEVICE:<role>:<common_name>:<device_name>:<serial>``; None if it
    is not a well-formed announcement."""
    if not text.startswith(DEVICE_PREFIX):
        return None
    parts = text[len(DEVICE_PREFIX):].split(":")
    if len(parts) < 4:
        return None
    role, common, name, serial = parts[0], parts[1], ":".join(parts[2:-1]), parts[-1]
    return DeviceAnnounce(role=role, common_name=common, name=name, serial=serial, port=port)


def next_backoff(current: float, initial: float, cap: float = BACKOFF_CAP_S) -> float:
    """Retry delay after ``current``: doubles, never above ``max(cap, initial)``."""
    return min(current * 2.0, max(cap, initial))


def probe_device(transport: MessageTransport, timeout: float,
                 poll_s: float = 0.01) -> Optional[DeviceAnnounce]:
    """Send ``HELLO`` on an open transport and return the ROMI announcement it
    answers with, or None within ``timeout`` seconds."""
    transport.send_text(HELLO)
    deadline = time.monotonic() + timeout
    while True:
        for item in transport.poll(poll_s):
            if isinstance(item, TextLine):
                dev = parse_device(item.text, transport.name)
                if dev is not None and dev.role == ROLE:
                    return dev
        if time.monotonic() >= deadline:
            return None


class _Pending:
    __slots__ = ("message", "future", "seq", "sent_at", "is_config")

    def __init__(self, message: Message, future: "Future[Ack]", is_config: bool = False):
        self.message = message
        self.future = future
        self.seq = 0
        self.sent_at = 0.0
        self.is_config = is_config


class RomiLinkClient:
    """See module docstring. Implements :class:`romi_link.api.LinkClient`."""

    def __init__(
        self,
        config: LinkConfig,
        transports: Optional[Dict[str, MessageTransport]] = None,
        *,
        resend_interval_s: float = 0.1,
        backoff_cap_s: float = BACKOFF_CAP_S,
        poll_s: float = 0.01,
    ) -> None:
        if config.mode not in ("usb", "uart", "auto"):
            raise ValueError(f"unknown link mode {config.mode!r}")
        if BOOTLOADER_BAUD in (config.usb_baud, config.uart_baud):
            raise ValueError("a 1200 baud port would reset the 32U4 into its bootloader")
        self.config = config
        self.resend_interval_s = resend_interval_s
        self.backoff_cap_s = backoff_cap_s
        self.poll_s = poll_s
        self.on_fast: Optional[Callable[[FastTelemetry], None]] = None
        self.on_slow: Optional[Callable[[SlowTelemetry], None]] = None
        self.on_seg_done: Optional[Callable[[SegDone], None]] = None
        self.on_status: Optional[Callable[[LinkStatus], None]] = None

        self._candidates: List[str] = {
            "usb": ["usb"], "uart": ["uart"], "auto": ["usb", "uart"],
        }[config.mode]
        self._transports: Dict[str, MessageTransport] = dict(transports or {})
        for name in self._candidates:
            if name not in self._transports:
                port, baud = ((config.usb_port, config.usb_baud) if name == "usb"
                              else (config.uart_port, config.uart_baud))
                self._transports[name] = SerialMessageTransport(name, port, baud)

        self._lock = threading.Lock()
        self._status = LinkStatus(state=LinkState.NO_ROBOT, detail="not started")
        self._commands: "queue.Queue[_Pending]" = queue.Queue()
        self._jog: Optional[Jog] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lost_frames = 0

        # session state (I/O thread only)
        self._inflight: Optional[_Pending] = None
        self._next_seq = SEQ_MIN
        self._last_report_seq: Optional[int] = None
        self._cur_seg = 0
        self._infer: Dict[int, int] = {}
        self._done_seen: List[int] = []

    # -- public API -----------------------------------------------------------

    @property
    def status(self) -> LinkStatus:
        with self._lock:
            return self._status

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="romi-link", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=5.0)
        self._thread = None
        for tr in self._transports.values():
            tr.close()
        self._fail_all(ConnectionError("link stopped"))

    def send_jog(self, jog: Jog) -> None:
        if self.status.state is LinkState.CONNECTED:
            with self._lock:
                self._jog = jog

    def send_seg(self, seg: Seg) -> "Future[Ack]":
        return self._submit(seg)

    def send_stop(self) -> "Future[Ack]":
        return self._submit(Stop())

    def send_estop(self) -> "Future[Ack]":
        return self._submit(Estop())

    def send_estop_clear(self) -> "Future[Ack]":
        return self._submit(EstopClear())

    def set_leds(self, mask: int, values: int) -> "Future[Ack]":
        return self._submit(SetLeds(mask, values))

    def set_pose(self, x: int, y: int, yaw: int) -> "Future[Ack]":
        return self._submit(SetPose(x, y, yaw))

    def set_identity(self, uid: int, name: str) -> "Future[Ack]":
        return self._submit(SetIdentity(uid, name))

    # -- submission -----------------------------------------------------------

    def _submit(self, message: Message) -> "Future[Ack]":
        fut: "Future[Ack]" = Future()
        state = self.status.state
        if state in (LinkState.NO_ROBOT, LinkState.DISCOVERING):
            fut.set_exception(ConnectionError("no robot link"))
        elif state is LinkState.CONFIG_REJECTED and isinstance(message, Seg):
            fut.set_result(Ack(0, Status.NOT_CONFIGURED))
        else:
            self._commands.put(_Pending(message, fut))
        return fut

    def _fail_all(self, exc: Exception) -> None:
        pend = self._inflight
        self._inflight = None
        if pend is not None and not pend.future.done():
            pend.future.set_exception(exc)
        while True:
            try:
                p = self._commands.get_nowait()
            except queue.Empty:
                break
            if not p.future.done():
                p.future.set_exception(exc)
        with self._lock:
            self._jog = None

    # -- status ---------------------------------------------------------------

    def _set_status(self, **changes) -> None:
        with self._lock:
            new = dataclasses.replace(self._status, **changes)
            if new == self._status:
                return
            self._status = new
        self._call(self.on_status, new)

    @staticmethod
    def _call(cb, arg) -> None:
        if cb is None:
            return
        try:
            cb(arg)
        except Exception:
            log.exception("romi_link callback raised")

    # -- I/O thread -----------------------------------------------------------

    def _run(self) -> None:
        delay = self.config.retry_backoff_s
        try:
            while not self._stop.is_set():
                self._set_status(state=LinkState.DISCOVERING, port="", device=None,
                                 detail="sending HELLO")
                found = self._discover()
                if found is None:
                    if self._stop.is_set():
                        break
                    self._set_status(state=LinkState.NO_ROBOT, port="", device=None,
                                     detail=f"no robot answered; retrying in {delay:.2f}s")
                    log.warning("no ROMI robot found; retrying in %.2fs", delay)
                    self._stop.wait(delay)
                    delay = next_backoff(delay, self.config.retry_backoff_s, self.backoff_cap_s)
                    continue
                delay = self.config.retry_backoff_s
                name, dev = found
                log.info("link: using %s, robot name %r (serial %s)", name, dev.name, dev.serial)
                reason = self._session(self._transports[name], dev)
                self._transports[name].close()
                self._fail_all(ConnectionError(reason))
                if not self._stop.is_set():
                    log.warning("link lost (%s); rediscovering", reason)
                    self._set_status(state=LinkState.NO_ROBOT, port="", device=None,
                                     detail=f"link lost: {reason}")
        finally:
            for tr in self._transports.values():
                tr.close()

    def _discover(self) -> Optional[Tuple[str, DeviceAnnounce]]:
        waiting: List[str] = []
        for name in self._candidates:
            tr = self._transports[name]
            try:
                if not tr.is_open:
                    tr.open()
                tr.send_text(HELLO)
                waiting.append(name)
            except Exception as exc:
                log.debug("cannot probe %s: %s", name, exc)
                tr.close()
        answers: Dict[str, DeviceAnnounce] = {}
        deadline = time.monotonic() + self.config.hello_timeout_s
        while waiting and not self._stop.is_set():
            for name in list(waiting):
                tr = self._transports[name]
                try:
                    items = tr.poll(self.poll_s)
                except Exception as exc:
                    log.debug("%s failed while probing: %s", name, exc)
                    tr.close()
                    waiting.remove(name)
                    continue
                for item in items:
                    if not isinstance(item, TextLine):
                        continue
                    dev = parse_device(item.text, name)
                    if dev is None:
                        continue
                    if dev.role != ROLE:
                        log.info("ignoring non-ROMI device on %s: %s", name, item.text)
                        continue
                    answers[name] = dev
                    waiting.remove(name)
                    break
            if "usb" in answers or time.monotonic() >= deadline:
                break
        chosen = next((n for n in self._candidates if n in answers), None)
        for name in self._candidates:
            if name != chosen:
                self._transports[name].close()
        if chosen is None or self._stop.is_set():
            return None
        try:
            # Make the chosen port the one that sent the latest HELLO.
            self._transports[chosen].send_text(HELLO)
        except Exception as exc:
            log.debug("HELLO on chosen %s failed: %s", chosen, exc)
            return None
        return chosen, answers[chosen]

    def _session(self, tr: MessageTransport, dev: DeviceAnnounce) -> str:
        """Run one connected session on ``tr``; return why it ended."""
        self._next_seq = SEQ_MIN
        self._last_report_seq = None
        self._cur_seg = 0
        self._infer.clear()
        self._done_seen.clear()
        cfg = self.config
        cfg_fut: "Future[Ack]" = Future()
        self._inflight = None
        pending_cfg = _Pending(
            Config(cfg.wheel_accel, cfg.track_width, cfg.count_len, cfg.tlm_period,
                   cfg.timeout_margin), cfg_fut, is_config=True)
        self._set_status(state=LinkState.CONFIGURING, port=tr.name, device=dev,
                         detail="CONFIG sent")
        dead_after = cfg.dead_link_periods * cfg.tlm_period / 1000.0
        last_rx = time.monotonic()
        try:
            self._send_reliable(tr, pending_cfg)
            while not self._stop.is_set():
                items = tr.poll(self.poll_s)
                now = time.monotonic()
                if items:
                    last_rx = now
                for item in items:
                    if isinstance(item, Frame):
                        self._on_frame(item, now)
                if now - last_rx > dead_after:
                    return f"no data for {now - last_rx:.2f}s"
                self._pump(tr, now)
        except Exception as exc:
            return f"I/O error: {exc}"
        return "stopped"

    def _send_reliable(self, tr: MessageTransport, pend: _Pending) -> None:
        pend.seq = self._alloc_seq()
        pend.sent_at = time.monotonic()
        self._inflight = pend
        tr.send_frame(pend.message, pend.seq)

    def _alloc_seq(self) -> int:
        seq = self._next_seq
        self._next_seq = SEQ_MIN if seq >= SEQ_MAX else seq + 1
        return seq

    def _pump(self, tr: MessageTransport, now: float) -> None:
        pend = self._inflight
        if pend is not None:
            if now - pend.sent_at >= self.resend_interval_s:
                pend.sent_at = now
                tr.send_frame(pend.message, pend.seq)  # same seq: a resend
            return
        state = self.status.state
        if state is LinkState.CONFIGURING:
            return
        while True:
            try:
                nxt = self._commands.get_nowait()
            except queue.Empty:
                break
            if nxt.future.done():
                continue
            if state is LinkState.CONFIG_REJECTED and isinstance(nxt.message, Seg):
                nxt.future.set_result(Ack(0, Status.NOT_CONFIGURED))
                continue
            self._send_reliable(tr, nxt)
            return
        if state is LinkState.CONNECTED:
            with self._lock:
                jog, self._jog = self._jog, None
            if jog is not None:
                tr.send_frame(jog, self._alloc_seq())

    # -- incoming -------------------------------------------------------------

    def _on_frame(self, frame: Frame, now: float) -> None:
        msg = frame.message
        if isinstance(msg, AckMsg):
            self._complete(frame.seq, msg.status)
            return
        self._count_loss(frame.seq)
        if isinstance(msg, TlmFast):
            self._complete(msg.ack_seq, msg.ack_status)
            fast = FastTelemetry(
                rx_time=now, report_seq=frame.seq, t_ms=msg.t, ack_seq=msg.ack_seq,
                ack_status=msg.ack_status, seg_id=msg.seg_id, queue=msg.queue,
                flags=msg.flags, enc_l=msg.enc_l, enc_r=msg.enc_r, vel_l=msg.vel_l,
                vel_r=msg.vel_r, ref_l=msg.ref_l, ref_r=msg.ref_r, yaw=msg.yaw,
                x=msg.x, y=msg.y, gyro=tuple(msg.gyro), accel=tuple(msg.accel))
            self._call(self.on_fast, fast)
            self._infer_seg_done(msg.seg_id, now)
        elif isinstance(msg, TlmSlow):
            self._call(self.on_slow, SlowTelemetry(
                rx_time=now, report_seq=frame.seq, battery_mv=msg.battery_mv,
                buttons=msg.buttons, crc_errors=msg.crc_errors,
                rx_overruns=msg.rx_overruns, i2c_errors=msg.i2c_errors,
                loop_overruns=msg.loop_overruns, impact_count=msg.impact_count,
                impact_peak=msg.impact_peak, skid_count=msg.skid_count,
                skid_peak=msg.skid_peak, uptime_s=msg.uptime_s))
        elif isinstance(msg, SegDoneMsg):
            self._done_seen.append(msg.seg_id)
            del self._done_seen[:-16]
            self._infer.pop(msg.seg_id, None)
            self._call(self.on_seg_done, SegDone(
                rx_time=now, seg_id=msg.seg_id, reason=msg.reason, flags=msg.flags,
                time_diff_ms=msg.time_diff, overshoot=msg.overshoot))

    def _complete(self, seq: int, status: int) -> None:
        pend = self._inflight
        if pend is None or pend.seq != seq:
            return
        self._inflight = None
        ack = Ack(seq, status)
        if not pend.future.done():
            pend.future.set_result(ack)
        if pend.is_config:
            if status == Status.OK:
                self._set_status(state=LinkState.CONNECTED, detail="configured")
            else:
                self._set_status(state=LinkState.CONFIG_REJECTED,
                                 detail=f"CONFIG rejected (status {status}); driving refused")
                log.error("CONFIG rejected with status %s", status)

    def _count_loss(self, report_seq: int) -> None:
        last = self._last_report_seq
        self._last_report_seq = report_seq
        if last is None:
            return
        gap = (report_seq - last - 1) & 0xFF
        if gap:
            self._lost_frames += gap
            self._set_status(lost_frames=self._lost_frames)

    def _infer_seg_done(self, seg_id: int, now: float) -> None:
        for sid in list(self._infer):
            self._infer[sid] -= 1
            if self._infer[sid] <= 0:
                del self._infer[sid]
                self._call(self.on_seg_done, SegDone(
                    rx_time=now, seg_id=sid, reason=SegReason.DONE, flags=0,
                    time_diff_ms=0, overshoot=0, inferred=True))
        if seg_id != self._cur_seg:
            if self._cur_seg != 0 and self._cur_seg not in self._done_seen:
                self._infer[self._cur_seg] = SEG_DONE_GRACE_FRAMES
            if seg_id != 0 and seg_id in self._done_seen:
                self._done_seen.remove(seg_id)  # id reused after seq wrap
            self._cur_seg = seg_id


def create_link_client(
    config: LinkConfig,
    transports: Optional[Dict[str, MessageTransport]] = None,
    **kwargs,
) -> RomiLinkClient:
    """Entry point named in ``romi_link.api``. Extra keyword arguments
    (``resend_interval_s``, ``backoff_cap_s``, ``poll_s``) tune timing."""
    return RomiLinkClient(config, transports, **kwargs)
