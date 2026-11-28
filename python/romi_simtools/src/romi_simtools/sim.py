"""Start, stop and drive the real-time simulated robot (``romi_sim``).

Pure standard library (no rclpy, no third-party imports), so it works on the
host and inside the ROS container. The control channel and the truth feed are
documented in docs/design/sim-control-protocol.md.

Typical use::

    with SimProcess() as sim:                 # firmware (the real core)
        port = sim.open_port("usb")           # a raw pty, like a serial device
        port.write(b"...")
        sim.inject_corrupt("usb", "rx", 0.01)
        feed = sim.truth_feed(rate_hz=50)
        print(feed.read())                    # {'t':..., 'x':..., ...}

``SimProcess(program="bench")`` runs a Hal probe instead of the firmware (echo
on both ports, motors from :meth:`SimProcess.set_motors`); it is how the fault
tests observe their effects.
"""
from __future__ import annotations

import json
import os
import select
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

__all__ = [
    "SimError",
    "SimBinaryNotFound",
    "SimProcess",
    "PtyPort",
    "TruthFeed",
    "find_sim_binary",
    "build_sim",
    "repo_root",
]


class SimError(RuntimeError):
    """The simulator refused a command or misbehaved."""


class SimBinaryNotFound(SimError):
    """No romi_sim executable could be located."""


# ---------------------------------------------------------------------------
# Locating (and, if needed, building) the executable
# ---------------------------------------------------------------------------

_MACHO_MAGIC = {
    b"\xfe\xed\xfa\xce", b"\xfe\xed\xfa\xcf", b"\xce\xfa\xed\xfe",
    b"\xcf\xfa\xed\xfe", b"\xca\xfe\xba\xbe",
}


def repo_root() -> Path:
    env = os.environ.get("ROMI_REPO")
    if env:
        return Path(env)
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "sim" / "CMakeLists.txt").exists():
            return parent
    return here.parents[4]


def _native(path: Path) -> bool:
    """True if `path` is an executable for this operating system (a build
    directory is shared between the host and the Linux container)."""
    try:
        if not (path.is_file() and os.access(path, os.X_OK)):
            return False
        with open(path, "rb") as f:
            magic = f.read(4)
    except OSError:
        return False
    if sys.platform == "darwin":
        return magic in _MACHO_MAGIC
    return magic == b"\x7fELF"


def _default_build_dir() -> Path:
    # Separate directories per OS: the repo is bind-mounted into the container.
    return repo_root() / "build" / ("cpp" if sys.platform == "darwin" else "linux")


def find_sim_binary() -> Path:
    """Locate romi_sim: env ROMI_SIM_BIN, else the CMake build directory
    (env ROMI_BUILD_DIR, else build/cpp on macOS / build/linux on Linux)."""
    explicit = os.environ.get("ROMI_SIM_BIN")
    if explicit:
        p = Path(explicit)
        if not p.exists():
            raise SimBinaryNotFound(f"ROMI_SIM_BIN={explicit} does not exist")
        return p
    dirs: List[Path] = []
    if os.environ.get("ROMI_BUILD_DIR"):
        dirs.append(Path(os.environ["ROMI_BUILD_DIR"]))
    dirs.append(_default_build_dir())
    dirs.append(repo_root() / "build" / "cpp")
    for d in dirs:
        for rel in ("sim/romi_sim", "romi_sim"):
            if _native(d / rel):
                return d / rel
    raise SimBinaryNotFound(
        "romi_sim not found; build it (scripts/test-all.sh cpp, or "
        "`cmake -S . -B build/cpp && cmake --build build/cpp --target romi_sim`) "
        "or set ROMI_SIM_BIN")


def build_sim(build_dir: Optional[Path] = None) -> Path:
    """Configure and build the romi_sim target with CMake; return the binary."""
    cmake = shutil.which("cmake")
    if not cmake:
        raise SimBinaryNotFound("cmake not available to build romi_sim")
    build_dir = build_dir or _default_build_dir()
    root = repo_root()
    subprocess.run([cmake, "-S", str(root), "-B", str(build_dir),
                    "-DCMAKE_BUILD_TYPE=Debug"], check=True, stdout=subprocess.DEVNULL)
    subprocess.run([cmake, "--build", str(build_dir), "--target", "romi_sim", "-j", "4"],
                   check=True, stdout=subprocess.DEVNULL)
    return build_dir / "sim" / "romi_sim"


# ---------------------------------------------------------------------------
# A pty seen from the host side
# ---------------------------------------------------------------------------

class PtyPort:
    """The host side of one simulated serial port: the pty path opened raw,
    non-blocking, the way a serial library would."""

    def __init__(self, path: str):
        import termios
        import tty

        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[4] = attrs[5] = termios.B115200  # accepted and ignored by the sim
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except termios.error:
            pass

    def write(self, data: bytes) -> int:
        view = memoryview(data)
        sent = 0
        deadline = time.monotonic() + 2.0
        while sent < len(data) and time.monotonic() < deadline:
            try:
                sent += os.write(self.fd, view[sent:])
            except BlockingIOError:
                select.select([], [self.fd], [], 0.05)
            except OSError:
                break  # hangup / I/O error: the link is closed
        return sent

    def read(self, n: int = 4096, timeout: float = 0.0) -> bytes:
        """Up to n bytes; waits at most `timeout` seconds for the first byte.
        Returns b"" on timeout or when the link is closed."""
        try:
            r, _, _ = select.select([self.fd], [], [], timeout)
        except (OSError, ValueError):
            return b""
        if not r:
            return b""
        try:
            return os.read(self.fd, n)
        except (BlockingIOError, OSError):
            return b""

    def read_exactly(self, n: int, timeout: float = 2.0) -> bytes:
        """Exactly n bytes, or whatever arrived within `timeout`."""
        out = b""
        end = time.monotonic() + timeout
        while len(out) < n and time.monotonic() < end:
            out += self.read(n - len(out), max(0.0, min(0.05, end - time.monotonic())))
        return out

    def read_for(self, seconds: float) -> bytes:
        """Everything that arrives during `seconds`."""
        out = b""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            out += self.read(4096, min(0.02, max(0.0, end - time.monotonic())))
        return out

    def drain(self, settle: float = 0.05) -> bytes:
        return self.read_for(settle)

    def is_hung_up(self) -> bool:
        """True once the simulator has closed the pty master: a read returns
        end-of-file (macOS) or fails with EIO (Linux). A quiet, healthy port
        is not hung up. May consume one pending byte."""
        try:
            return os.read(self.fd, 1) == b""
        except BlockingIOError:
            return False
        except OSError:
            return True

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            finally:
                self.fd = -1

    def __enter__(self) -> "PtyPort":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


# ---------------------------------------------------------------------------
# Line-oriented JSON over TCP
# ---------------------------------------------------------------------------

class _LineSocket:
    def __init__(self, host: str, port: int, timeout: float = 5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.buf = b""

    def send(self, obj: Dict[str, Any]) -> None:
        self.sock.sendall(json.dumps(obj).encode() + b"\n")

    def readline(self, timeout: float) -> Optional[Dict[str, Any]]:
        end = time.monotonic() + timeout
        while b"\n" not in self.buf:
            left = end - time.monotonic()
            if left <= 0:
                return None
            r, _, _ = select.select([self.sock], [], [], left)
            if not r:
                return None
            chunk = self.sock.recv(65536)
            if not chunk:
                raise SimError("control connection closed by the simulator")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return json.loads(line)

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass


class TruthFeed:
    """A subscription to the ground-truth feed on its own connection."""

    def __init__(self, host: str, port: int, rate_hz: Optional[float] = None):
        self._conn = _LineSocket(host, port)
        req: Dict[str, Any] = {"id": 1, "cmd": "subscribe", "truth": True}
        if rate_hz is not None:
            req["rate_hz"] = rate_hz
        self._conn.send(req)
        while True:  # the reply may be preceded by early truth events
            msg = self._conn.readline(5.0)
            if msg is None:
                raise SimError("no reply to subscribe")
            if msg.get("id") == 1:
                if not msg.get("ok"):
                    raise SimError(msg.get("error", "subscribe failed"))
                break
        self.latest: Optional[Dict[str, Any]] = None

    def read(self, timeout: float = 2.0) -> Optional[Dict[str, Any]]:
        """The next truth event, or None on timeout."""
        end = time.monotonic() + timeout
        while True:
            msg = self._conn.readline(max(0.0, end - time.monotonic()))
            if msg is None:
                return None
            if msg.get("event") == "truth":
                self.latest = msg
                return msg

    def collect(self, seconds: float) -> List[Dict[str, Any]]:
        """All truth events arriving during `seconds`."""
        out = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = self.read(max(0.0, end - time.monotonic()))
            if msg is not None:
                out.append(msg)
        return out

    def close(self) -> None:
        self._conn.close()


# ---------------------------------------------------------------------------
# The process
# ---------------------------------------------------------------------------

class SimProcess:
    """One running ``romi_sim``.

    Ports, the EEPROM file and stderr live in a private temporary directory
    unless paths are given. ``control_port=0`` (the default) lets the OS pick
    a free port, so parallel simulators never collide.
    """

    def __init__(
        self,
        *,
        binary: Optional[os.PathLike] = None,
        program: Optional[str] = None,
        usb_pty: Optional[str] = None,
        uart_pty: Optional[str] = None,
        no_usb: bool = False,
        no_uart: bool = False,
        control_host: str = "127.0.0.1",
        control_port: int = 0,
        eeprom: Optional[str] = None,
        seed: Optional[int] = None,
        truth_rate: Optional[float] = None,
        workdir: Optional[os.PathLike] = None,
        extra_args: Sequence[str] = (),
        ready_timeout: float = 10.0,
    ):
        self.binary = Path(binary) if binary else None
        self.program = program
        self._workdir = Path(workdir) if workdir else None
        self._own_workdir = False
        self.usb_pty = usb_pty
        self.uart_pty = uart_pty
        self.no_usb = no_usb
        self.no_uart = no_uart
        self.control_host = control_host
        self.control_port = control_port
        self.eeprom = eeprom
        self.seed = seed
        self.truth_rate = truth_rate
        self.extra_args = list(extra_args)
        self.ready_timeout = ready_timeout

        self.proc: Optional[subprocess.Popen] = None
        self.usb_path: Optional[str] = None
        self.uart_path: Optional[str] = None
        self.events: List[Dict[str, Any]] = []
        self._ctl: Optional[_LineSocket] = None
        self._next_id = 0
        self._ports: List[PtyPort] = []
        self._feeds: List[TruthFeed] = []

    # ---- lifecycle --------------------------------------------------------

    @property
    def workdir(self) -> Path:
        if self._workdir is None:
            self._workdir = Path(tempfile.mkdtemp(prefix="romi_sim_"))
            self._own_workdir = True
        self._workdir.mkdir(parents=True, exist_ok=True)
        return self._workdir

    @property
    def eeprom_path(self) -> str:
        return self.eeprom or str(self.workdir / "eeprom.bin")

    @property
    def stderr_text(self) -> str:
        try:
            return (self.workdir / "stderr.log").read_text()
        except OSError:
            return ""

    def start(self) -> "SimProcess":
        if self.proc is not None:
            raise SimError("already started")
        binary = self.binary or find_sim_binary()
        args = [str(binary)]
        if not self.no_usb:
            self.usb_pty = self.usb_pty or str(self.workdir / "usb")
            args += ["--usb-pty", self.usb_pty]
        else:
            args += ["--no-usb"]
        if not self.no_uart:
            self.uart_pty = self.uart_pty or str(self.workdir / "uart")
            args += ["--uart-pty", self.uart_pty]
        else:
            args += ["--no-uart"]
        args += ["--control-host", self.control_host, "--control-port", str(self.control_port),
                 "--eeprom", self.eeprom_path]
        if self.program:
            args += ["--program", self.program]
        if self.seed is not None:
            args += ["--seed", str(self.seed)]
        if self.truth_rate is not None:
            args += ["--truth-rate", str(self.truth_rate)]
        args += self.extra_args

        self._stderr_file = open(self.workdir / "stderr.log", "wb")
        self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=self._stderr_file,
                                     stdin=subprocess.DEVNULL)
        try:
            self._wait_ready()
        except BaseException:
            self.stop()
            raise
        return self

    def _wait_ready(self) -> None:
        assert self.proc and self.proc.stdout
        fd = self.proc.stdout.fileno()
        end = time.monotonic() + self.ready_timeout
        buf = b""
        while b"\n" not in buf:
            left = end - time.monotonic()
            if left <= 0:
                raise SimError("romi_sim did not print READY in time\n" + self.stderr_text)
            r, _, _ = select.select([fd], [], [], min(left, 0.2))
            if r:
                chunk = os.read(fd, 4096)
                if not chunk:
                    code = self.proc.wait()
                    raise SimError(f"romi_sim exited with {code} before READY\n{self.stderr_text}")
                buf += chunk
            elif self.proc.poll() is not None:
                raise SimError(f"romi_sim exited with {self.proc.returncode} before READY\n{self.stderr_text}")
        line = buf.split(b"\n", 1)[0].decode()
        parts = line.split()
        if not parts or parts[0] != "READY":
            raise SimError(f"unexpected first line from romi_sim: {line!r}")
        fields = dict(p.split("=", 1) for p in parts[1:])
        self.usb_path = None if fields.get("usb") == "-" else fields.get("usb")
        self.uart_path = None if fields.get("uart") == "-" else fields.get("uart")
        host, _, port = fields["control"].rpartition(":")
        self.control_host, self.control_port = host, int(port)
        self._ctl = _LineSocket(self.control_host, self.control_port)

    def stop(self, timeout: float = 5.0) -> Optional[int]:
        """Shut down (control `shutdown`, then SIGTERM, then SIGKILL); return
        the exit code. Safe to call more than once."""
        for feed in self._feeds:
            feed.close()
        self._feeds = []
        for port in self._ports:
            port.close()
        self._ports = []
        code = None
        if self.proc is not None:
            if self.proc.poll() is None and self._ctl is not None:
                try:
                    self._ctl.send({"id": 0, "cmd": "shutdown"})
                except OSError:
                    pass
            if self._ctl is not None:
                self._ctl.close()
                self._ctl = None
            try:
                code = self.proc.wait(timeout)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    code = self.proc.wait(timeout)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    code = self.proc.wait()
            if self.proc.stdout:
                self.proc.stdout.close()
            self._stderr_file.close()
            self.proc = None
        return code  # the workdir is kept so a restart can reuse the EEPROM file

    def cleanup(self) -> None:
        """stop() and delete the private temporary directory."""
        self.stop()
        if self._own_workdir and self._workdir is not None:
            shutil.rmtree(self._workdir, ignore_errors=True)
            self._workdir = None
            self._own_workdir = False

    def terminate(self, sig: int = signal.SIGTERM, timeout: float = 5.0) -> int:
        """Send a signal and wait for the exit code (clean exit = 0)."""
        assert self.proc is not None
        self.proc.send_signal(sig)
        return self.proc.wait(timeout)

    def __enter__(self) -> "SimProcess":
        return self.start() if self.proc is None else self

    def __exit__(self, *exc: Any) -> None:
        self.cleanup()

    @property
    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    # ---- ports and feeds ---------------------------------------------------

    def port_path(self, which: str) -> str:
        path = self.usb_path if which == "usb" else self.uart_path
        if not path:
            raise SimError(f"port {which} is disabled")
        return path

    def open_port(self, which: str) -> PtyPort:
        """Open the pty of 'usb' or 'uart' as a raw serial device."""
        port = PtyPort(self.port_path(which))
        self._ports.append(port)
        return port

    def truth_feed(self, rate_hz: Optional[float] = None) -> TruthFeed:
        feed = TruthFeed(self.control_host, self.control_port, rate_hz)
        self._feeds.append(feed)
        return feed

    # ---- control channel -----------------------------------------------------

    def command(self, cmd: str, **params: Any) -> Dict[str, Any]:
        """Send one command and return the reply (raises SimError if ok is
        false). Events that arrive meanwhile are appended to ``events``."""
        reply = self.command_raw(cmd, **params)
        if not reply.get("ok"):
            raise SimError(f"{cmd}: {reply.get('error')}")
        return reply

    def command_raw(self, cmd: str, **params: Any) -> Dict[str, Any]:
        if self._ctl is None:
            raise SimError("not started")
        self._next_id += 1
        rid = self._next_id
        self._ctl.send({"id": rid, "cmd": cmd, **params})
        end = time.monotonic() + 5.0
        while True:
            msg = self._ctl.readline(max(0.0, end - time.monotonic()))
            if msg is None:
                raise SimError(f"no reply to {cmd}")
            if msg.get("id") == rid:
                return msg
            if "event" in msg:
                self.events.append(msg)

    def wait_event(self, event: str, timeout: float = 2.0, **match: Any) -> Dict[str, Any]:
        """Wait for an event line (for example the link event) on the control
        connection."""
        end = time.monotonic() + timeout
        while True:
            for i, ev in enumerate(self.events):
                if ev.get("event") == event and all(ev.get(k) == v for k, v in match.items()):
                    return self.events.pop(i)
            assert self._ctl is not None
            msg = self._ctl.readline(max(0.0, end - time.monotonic()))
            if msg is None:
                raise SimError(f"timed out waiting for event {event} {match}")
            if "event" in msg:
                self.events.append(msg)

    # ---- commands (one per control-protocol command) ------------------------

    def state(self) -> Dict[str, Any]:
        return self.command("state")["state"]

    def reset(self, eeprom: bool = False) -> None:
        self.command("reset", eeprom=eeprom)

    def inject_corrupt(self, port: str, direction: str, rate: float) -> None:
        self.command("corrupt", port=port, dir=direction, rate=rate)

    def inject_drop(self, port: str, direction: str, rate: float) -> None:
        self.command("drop", port=port, dir=direction, rate=rate)

    def inject_link_close(self, port: str) -> None:
        self.command("link_close", port=port)

    def inject_link_open(self, port: str) -> None:
        self.command("link_open", port=port)

    def inject_stall(self, wheel: str, on: bool = True) -> None:
        self.command("stall", wheel=wheel, on=on)

    def inject_slip(self, wheel: str, factor: float) -> None:
        self.command("slip", wheel=wheel, factor=factor)

    def inject_push(self, vx: float = 0.0, vy: float = 0.0, omega: float = 0.0,
                    duration_ms: Optional[float] = None) -> None:
        params: Dict[str, Any] = {"vx": vx, "vy": vy, "omega": omega}
        if duration_ms is not None:
            params["duration_ms"] = duration_ms
        self.command("push", **params)

    def inject_battery(self, mv: float) -> None:
        self.command("battery", mv=mv)

    def inject_buttons(self, mask: int) -> None:
        self.command("buttons", mask=mask)

    def inject_imu_fail(self, on: bool = True) -> None:
        self.command("imu_fail", on=on)

    def inject_loop_delay(self, ms: float) -> None:
        self.command("loop_delay", ms=ms)

    def inject_loop_hang(self, ms: float) -> None:
        self.command("loop_hang", ms=ms)

    def faults_clear(self) -> None:
        self.command("faults_clear")

    def set_motors(self, left: int, right: int) -> None:
        """Bench program only: drive the motors directly."""
        self.command("motors", left=left, right=right)
