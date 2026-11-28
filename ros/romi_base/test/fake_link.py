"""In-process fake of ``romi_link.api.LinkClient`` for the node tests."""
import threading
import time
from concurrent.futures import Future

from romi_link.telemetry import (
    Ack, DeviceAnnounce, FastTelemetry, LinkState, LinkStatus, SegDone, SegReason, Status,
)
from romi_proto.messages import Estop, EstopClear, Jog, Seg, Stop


class FakeLinkClient:
    def __init__(self, config=None, auto_seg_done=True, seg_ms=30):
        self.config = config
        self.on_fast = self.on_slow = self.on_seg_done = self.on_status = None
        self._status = LinkStatus(LinkState.NO_ROBOT)
        self.sent = []                # every command object, in order
        self.leds = []
        self.poses = []
        self.ack_status = Status.OK   # status for every non-jog ack
        self.auto_seg_done = auto_seg_done
        self.seg_ms = seg_ms
        self.flags = 0  # FastFlag bits
        self.fast_kw = {}
        self.queue = 0
        self.started = False
        self._seq = 0
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self.rate_hz = 50.0

    # --- LinkClient ---
    @property
    def status(self):
        return self._status

    def start(self):
        self.started = True
        self._thread = threading.Thread(target=self._telemetry, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(2)

    def _ack(self, msg):
        f = Future()
        self.sent.append(msg)
        f.set_result(Ack(1, self.ack_status))
        return f

    def send_jog(self, jog):
        self.sent.append(jog)

    def send_seg(self, seg):
        f = self._ack(seg)
        if self.ack_status == Status.OK:
            if seg.replace:
                self.queue = 0
            self.queue += 1
        if self.auto_seg_done and self.ack_status == Status.OK:
            self._seq += 1
            sid = self._seq
            threading.Timer(self.seg_ms / 1000.0, self._done, (sid,)).start()
        return f

    def _done(self, sid):
        self.queue = max(0, self.queue - 1)
        if self.on_seg_done:
            self.on_seg_done(SegDone(time.monotonic(), sid, SegReason.DONE, 0, 0, 0))

    def send_stop(self):
        self.queue = 0
        return self._ack(Stop())

    def send_estop(self):
        self.flags |= 1
        return self._ack(Estop())

    def send_estop_clear(self):
        f = self._ack(EstopClear())
        if self.ack_status == Status.OK:
            self.flags &= ~1
        return f

    def set_leds(self, mask, values):
        self.leds.append((mask, values))
        f = Future()
        f.set_result(Ack(1, Status.OK))
        return f

    def set_pose(self, x, y, yaw):
        self.poses.append((x, y, yaw))
        f = Future()
        f.set_result(Ack(1, Status.OK))
        return f

    # --- test controls ---
    def set_state(self, state, detail=""):
        self._status = LinkStatus(
            state, "usb" if state == LinkState.CONNECTED else "",
            DeviceAnnounce("ROMI", "robot", "romi-7", "0000002A", "usb")
            if state == LinkState.CONNECTED else None, 0, detail)
        if self.on_status:
            self.on_status(self._status)

    def fast(self, **kw):
        base = dict(rx_time=time.monotonic(), report_seq=0, t_ms=0, ack_seq=0, ack_status=0,
                    seg_id=0, queue=self.queue, flags=self.flags, enc_l=0, enc_r=0, vel_l=0,
                    vel_r=0, ref_l=0, ref_r=0, yaw=0, x=0, y=0, gyro=(0, 0, 0),
                    accel=(0, 0, 0))
        base.update(self.fast_kw)
        base.update(kw)
        return FastTelemetry(**base)

    def _telemetry(self):
        while not self._stop.is_set():
            if self.on_fast and self._status.state == LinkState.CONNECTED:
                self.on_fast(self.fast())
            time.sleep(1.0 / self.rate_hz)

    def of_type(self, cls):
        return [m for m in self.sent if isinstance(m, cls)]
