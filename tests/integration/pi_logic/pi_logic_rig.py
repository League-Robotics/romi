"""A Pi in a box: the real link client + the real planner wired together the
way ``romi_base`` wires them, plus ground truth from the simulator.

Thread model: link callbacks run on the client's I/O thread; tests call from
the main thread. One re-entrant lock guards the planner and the recorded
results, so a future that is already done (callback runs inline) cannot
deadlock.
"""
import threading
import time

from romi_link.api import LinkConfig
from romi_link.client import create_link_client
from romi_link.telemetry import FastFlag, LinkState
from romi_planner.api import Limits, Reason
from romi_planner.planner import create_planner
from romi_proto import messages as m

#: Wall-clock allowance for anything that "should happen soon". Generous: the
#: machine is shared with other agents, and a real-time test that fails on load
#: is worse than a slow one.
SLOW = 15.0


class Rig:
    def __init__(self, sim, *, queue_depth=4, planner=True, limits=None, **cfg):
        self.sim = sim
        cfg.setdefault("usb_port", sim.usb_path or "")
        cfg.setdefault("uart_port", sim.uart_path or "")
        # pyserial cannot set the UART's 250000 baud on a macOS pty (ENOTTY from
        # IOSSIOSPEED); a pty ignores the speed anyway, so the sim runs at 115200.
        cfg.setdefault("uart_baud", 115200)
        cfg.setdefault("hello_timeout_s", 1.0)
        cfg.setdefault("retry_backoff_s", 0.3)
        self.config = LinkConfig(**cfg)
        self.limits = limits or Limits(queue_depth=queue_depth)
        self.lock = threading.RLock()
        self.link = create_link_client(self.config)
        self.planner = create_planner(self.limits)
        self.use_planner = planner
        self.fast = []        # every FastTelemetry
        self.slow = []
        self.seg_done = []
        self.statuses = []
        self.sent = []        # (command, Ack or exception) for reliable commands
        self.finished = []    # (Reason, message)
        self.latest = None
        self.link.on_fast = self._on_fast
        self.link.on_slow = self.slow.append
        self.link.on_seg_done = self._on_seg_done
        self.link.on_status = self._on_status
        self.truth = None

    # -- lifecycle ------------------------------------------------------------
    def start(self):
        self.truth = self.sim.truth_feed(rate_hz=50)
        self.link.start()
        return self

    def stop(self):
        self.link.stop()

    # -- glue (the romi_base pump) ---------------------------------------------
    def _on_fast(self, t):
        with self.lock:
            self.fast.append(t)
            self.latest = t
            if not self.use_planner:
                return
            out = self.planner.update(t, t.rx_time)
            for cmd in out.commands:
                self._send(cmd)
            if out.finished is not None:
                self.finished.append((out.finished, out.message))

    def _on_status(self, st):
        """Like romi_base: motion in progress when the link is lost is aborted
        and the planner starts afresh."""
        with self.lock:
            was = self.statuses[-1].state if self.statuses else None
            self.statuses.append(st)
            if was is LinkState.CONNECTED and st.state is not LinkState.CONNECTED:
                if self.planner.busy:
                    self.finished.append((Reason.ABORTED, "link lost"))
                self.planner = create_planner(self.limits)

    def _on_seg_done(self, d):
        with self.lock:
            self.seg_done.append(d)
            if self.use_planner:
                self.planner.on_seg_done(d)

    def _send(self, cmd):
        link = self.link
        if isinstance(cmd, m.Jog):
            link.send_jog(cmd)
            return
        if isinstance(cmd, m.Seg):
            fut = link.send_seg(cmd)
        elif isinstance(cmd, m.Stop):
            fut = link.send_stop()
        elif isinstance(cmd, m.Estop):
            fut = link.send_estop()
        else:
            raise AssertionError(f"unexpected planner output {cmd!r}")
        fut.add_done_callback(lambda f, c=cmd: self._acked(c, f))

    def _acked(self, cmd, fut):
        with self.lock:
            try:
                ack = fut.result()
            except Exception as exc:  # noqa: BLE001 - link lost etc.
                self.sent.append((cmd, exc))
                return
            self.sent.append((cmd, ack))
            if isinstance(cmd, m.Seg):
                if ack.status == m.Status.OK:
                    self.planner.on_acked(cmd)
                else:
                    self.planner.on_rejected(cmd, ack.status)

    def submit(self, request):
        with self.lock:
            self.planner.submit(request)

    # -- waiting ------------------------------------------------------------------
    def wait_for(self, cond, timeout=SLOW, what="condition"):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return True
            time.sleep(0.01)
        raise AssertionError(f"timed out after {timeout}s waiting for {what}; "
                             f"status={self.link.status} finished={self.finished[-3:]}")

    def wait_connected(self, timeout=SLOW):
        self.wait_for(lambda: self.link.status.state is LinkState.CONNECTED, timeout,
                      "link CONNECTED")

    def wait_calibrated(self, timeout=SLOW):
        self.wait_for(lambda: self.latest is not None
                      and not self.latest.flags & FastFlag.GYRO_CALIBRATING, timeout,
                      "gyro calibration to end")

    def wait_finished(self, n=1, timeout=SLOW):
        self.wait_for(lambda: len(self.finished) >= n, timeout, f"{n} finished request(s)")
        return self.finished[n - 1]

    def wait_idle(self, timeout=SLOW, settle=0.4):
        """Robot at rest (reference zero) for ``settle`` seconds of fast frames."""
        def at_rest():
            t = self.latest
            return t is not None and t.ref_l == 0 and t.ref_r == 0 and t.queue == 0 \
                and not t.flags & FastFlag.JOG_ACTIVE
        self.wait_for(at_rest, timeout, "reference velocity zero")
        time.sleep(settle)

    def pump(self, seconds):
        time.sleep(seconds)

    def pose(self):
        """Ground truth (x m, y m, yaw rad) from the simulator."""
        s = self.sim.state()
        return s["x"], s["y"], s["yaw"]


def wait_truth_rest(sim, timeout=SLOW, quiet=0.5, eps=0.004):
    """Wait until the TRUE wheel speeds stay below ``eps`` m/s for ``quiet``
    seconds (the position hold swings back slightly for ~0.3 s after a stop,
    so one quiet sample is not enough)."""
    end = time.monotonic() + timeout
    since = None
    while time.monotonic() < end:
        s = sim.state()
        if abs(s["vl"]) < eps and abs(s["vr"]) < eps:
            since = since or time.monotonic()
            if time.monotonic() - since >= quiet:
                return s
        else:
            since = None
        time.sleep(0.03)
    raise AssertionError(f"robot never came to rest: {sim.state()}")
