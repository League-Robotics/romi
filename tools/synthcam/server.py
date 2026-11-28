"""Pure-Python MJPEG HTTP server (pillow only).

    python -m synthcam [--port 8090] [--source pattern]
    python -m synthcam --source truth --truth host:port

Endpoints: /camera.mjpg (multipart/x-mixed-replace), /frame.jpg (one JPEG).
The truth source subscribes to the simulator truth feed
(docs/design/sim-control-protocol.md) and draws the robot top-down; while the
feed is absent it falls back to the moving test pattern and keeps retrying.
"""
from __future__ import annotations

import argparse
import io
import json
import math
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw

W, H = 320, 240
BOUNDARY = "romiframe"


def _jpeg(img: Image.Image) -> bytes:
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=80)
    return buf.getvalue()


def render_pattern(t: float) -> Image.Image:
    """Moving test pattern: colour bars scrolling with time, plus a sweeping bar."""
    img = Image.new("RGB", (W, H), (20, 20, 30))
    d = ImageDraw.Draw(img)
    colours = [(220, 60, 60), (60, 200, 60), (60, 90, 220), (230, 200, 50)]
    off = int(t * 60) % W
    bw = 40
    for i in range(-1, W // bw + 2):
        x = i * bw + off
        d.rectangle([x, 0, x + bw - 1, H // 2], fill=colours[i % len(colours)])
    sx = int((math.sin(t * 2) * 0.5 + 0.5) * (W - 10))
    d.rectangle([sx, H // 2 + 10, sx + 10, H - 10], fill=(255, 255, 255))
    d.text((6, H - 14), "synthcam pattern t=%.1f" % t, fill=(200, 200, 200))
    return img


def render_truth(x: float, y: float, yaw: float, scale: float = 80.0) -> Image.Image:
    """Top-down view centred on the robot: a world grid (1 line per 0.25 m)
    that moves as the robot moves, and the robot drawn with a heading arrow.
    World x forward / y left; image up = world +x at yaw 0 is not required:
    the view is world-fixed (image right = +x, image up = +y)."""
    img = Image.new("RGB", (W, H), (30, 34, 40))
    d = ImageDraw.Draw(img)
    cx, cy = W / 2, H / 2
    step = 0.25
    # grid lines in world coordinates, offset by robot position
    i0 = math.floor((x - cx / scale) / step)
    i1 = math.ceil((x + cx / scale) / step)
    for i in range(i0, i1 + 1):
        px = cx + (i * step - x) * scale
        major = i % 4 == 0
        d.line([(px, 0), (px, H)], fill=(90, 100, 110) if major else (50, 56, 62))
    j0 = math.floor((y - cy / scale) / step)
    j1 = math.ceil((y + cy / scale) / step)
    for j in range(j0, j1 + 1):
        py = cy - (j * step - y) * scale
        major = j % 4 == 0
        d.line([(0, py), (W, py)], fill=(90, 100, 110) if major else (50, 56, 62))
    # origin marker
    ox, oy = cx + (0 - x) * scale, cy - (0 - y) * scale
    d.ellipse([ox - 4, oy - 4, ox + 4, oy + 4], outline=(255, 200, 0))
    # robot body (~0.15 m square) rotated by yaw
    half_l, half_w = 0.08, 0.075
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for lx, ly in ((half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w)):
        wx, wy = lx * c - ly * s, lx * s + ly * c
        pts.append((cx + wx * scale, cy - wy * scale))
    d.polygon(pts, fill=(70, 160, 230), outline=(255, 255, 255))
    tip = (cx + (half_l * 1.8) * c * scale, cy - (half_l * 1.8) * s * scale)
    d.line([(cx, cy), tip], fill=(255, 80, 80), width=3)
    d.text((6, H - 14), "x=%.2f y=%.2f yaw=%.2f" % (x, y, yaw), fill=(200, 200, 200))
    return img


class PatternSource:
    name = "pattern"

    def frame(self) -> bytes:
        return _jpeg(render_pattern(time.time()))

    def close(self) -> None:
        pass


class TruthSource:
    """Draws the simulated robot from the truth feed; pattern until data arrives."""

    name = "truth"

    def __init__(self, host: str, port: int, retry_s: float = 1.0, stale_s: float = 2.0):
        self.host, self.port, self.retry_s, self.stale_s = host, port, retry_s, stale_s
        self._pose: tuple[float, float, float] | None = None
        self._pose_at = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._sock: socket.socket | None = None
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._pose is not None and time.time() - self._pose_at < self.stale_s

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                s = socket.create_connection((self.host, self.port), timeout=2)
                self._sock = s
                s.settimeout(self.stale_s * 2)
                s.sendall(json.dumps({"id": 1, "cmd": "subscribe", "truth": True}).encode() + b"\n")
                for line in s.makefile("r", encoding="utf-8"):
                    try:
                        m = json.loads(line)
                    except ValueError:
                        continue
                    if m.get("event") == "truth":
                        with self._lock:
                            self._pose = (float(m["x"]), float(m["y"]), float(m["yaw"]))
                            self._pose_at = time.time()
            except (OSError, ValueError, KeyError):
                pass
            finally:
                if self._sock:
                    try:
                        self._sock.close()
                    except OSError:
                        pass
                    self._sock = None
            self._stop.wait(self.retry_s)

    def frame(self) -> bytes:
        with self._lock:
            pose = self._pose if self.connected_unlocked() else None
        if pose is None:
            return _jpeg(render_pattern(time.time()))
        return _jpeg(render_truth(*pose))

    def connected_unlocked(self) -> bool:
        return self._pose is not None and time.time() - self._pose_at < self.stale_s

    def close(self) -> None:
        self._stop.set()
        if self._sock:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):  # quiet
        pass

    def do_GET(self):
        src = self.server.source
        path = self.path.split("?")[0]
        if path == "/frame.jpg":
            data = src.frame()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif path == "/camera.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=" + BOUNDARY)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            period = 1.0 / self.server.fps
            try:
                while not self.server.stopping:
                    data = src.frame()
                    self.wfile.write(
                        ("--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                         % (BOUNDARY, len(data))).encode() + data + b"\r\n")
                    self.wfile.flush()
                    time.sleep(period)
            except (OSError, ValueError):
                pass
        else:
            self.send_error(404)


class CameraServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, source, host: str = "127.0.0.1", port: int = 8090, fps: float = 10.0):
        super().__init__((host, port), _Handler)
        self.source = source
        self.fps = fps
        self.stopping = False

    @property
    def port(self) -> int:
        return self.server_address[1]

    def start(self) -> "CameraServer":
        threading.Thread(target=self.serve_forever, daemon=True).start()
        return self

    def stop(self) -> None:
        self.stopping = True
        self.shutdown()
        self.server_close()
        self.source.close()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="synthcam", description=__doc__)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--source", choices=["pattern", "truth"], default="pattern")
    ap.add_argument("--truth", default="127.0.0.1:7777", help="sim control channel host:port")
    a = ap.parse_args(argv)
    if a.source == "truth":
        host, _, port = a.truth.rpartition(":")
        src = TruthSource(host or "127.0.0.1", int(port))
    else:
        src = PatternSource()
    srv = CameraServer(src, a.host, a.port, a.fps)
    print("synthcam %s on http://%s:%d/camera.mjpg" % (src.name, a.host, srv.port), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.stop()
    return 0
