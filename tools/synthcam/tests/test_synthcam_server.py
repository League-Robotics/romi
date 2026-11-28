import io
import json
import socketserver
import threading
import time
import urllib.request

from PIL import Image, ImageChops

from synthcam import CameraServer, PatternSource, TruthSource


def fetch_frame(port):
    with urllib.request.urlopen("http://127.0.0.1:%d/frame.jpg" % port, timeout=5) as r:
        assert r.headers["Content-Type"] == "image/jpeg"
        data = r.read()
    img = Image.open(io.BytesIO(data))
    img.load()
    return img


def differs(a, b):
    return ImageChops.difference(a.convert("RGB"), b.convert("RGB")).getbbox() is not None


class FakeSim:
    """Serves the truth feed of sim-control-protocol.md on a TCP port."""

    def __init__(self):
        self.pose = [0.0, 0.0, 0.0]
        sim = self

        class H(socketserver.StreamRequestHandler):
            def handle(self):
                line = self.rfile.readline()
                req = json.loads(line)
                assert req["cmd"] == "subscribe" and req["truth"] is True
                self.wfile.write(json.dumps({"id": req["id"], "ok": True}).encode() + b"\n")
                while True:
                    x, y, yaw = sim.pose
                    ev = {"event": "truth", "t": 0.0, "x": x, "y": y, "yaw": yaw, "vl": 0, "vr": 0}
                    try:
                        self.wfile.write(json.dumps(ev).encode() + b"\n")
                        self.wfile.flush()
                    except OSError:
                        return
                    time.sleep(0.02)

        class S(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

        self.srv = S(("127.0.0.1", 0), H)
        self.port = self.srv.server_address[1]
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def close(self):
        self.srv.shutdown()
        self.srv.server_close()


def test_pattern_frames_are_valid_jpeg_and_move():
    srv = CameraServer(PatternSource()).start()
    try:
        a = fetch_frame(srv.port)
        assert a.format == "JPEG" and a.size == (320, 240)
        time.sleep(0.3)
        assert differs(a, fetch_frame(srv.port))
    finally:
        srv.stop()


def test_mjpeg_stream_parts():
    srv = CameraServer(PatternSource(), fps=20).start()
    try:
        r = urllib.request.urlopen("http://127.0.0.1:%d/camera.mjpg" % srv.port, timeout=5)
        assert r.headers["Content-Type"].startswith("multipart/x-mixed-replace")
        buf = b""
        while buf.count(b"--romiframe") < 3:
            buf += r.read1(65536)
        r.close()
        part = buf.split(b"--romiframe")[1]
        head, _, body = part.partition(b"\r\n\r\n")
        assert b"image/jpeg" in head
        Image.open(io.BytesIO(body.rstrip(b"\r\n"))).load()
    finally:
        srv.stop()


def test_truth_source_image_depends_on_pose():
    sim = FakeSim()
    src = TruthSource("127.0.0.1", sim.port, retry_s=0.1)
    srv = CameraServer(src).start()
    try:
        def settle():
            time.sleep(0.3)
            return fetch_frame(srv.port)
        deadline = time.time() + 5
        while not src.connected and time.time() < deadline:
            time.sleep(0.05)
        assert src.connected
        a = settle()
        sim.pose[:] = [0.5, 0.0, 0.0]
        b = settle()
        sim.pose[:] = [0.5, 0.0, 1.0]
        c = settle()
        assert differs(a, b), "moving must change the image"
        assert differs(b, c), "turning must change the image"
        sim.pose[:] = [0.5, 0.0, 1.0]
        assert not differs(c, settle()), "same pose gives same image"
    finally:
        srv.stop()
        sim.close()


def test_truth_source_falls_back_to_pattern_without_feed():
    # nothing listens on this port
    import socket
    s = socket.socket(); s.bind(("127.0.0.1", 0)); dead = s.getsockname()[1]; s.close()
    src = TruthSource("127.0.0.1", dead, retry_s=0.1)
    srv = CameraServer(src).start()
    try:
        a = fetch_frame(srv.port)
        assert a.format == "JPEG"
        assert not src.connected
        time.sleep(0.3)
        assert differs(a, fetch_frame(srv.port)), "pattern keeps moving"
    finally:
        srv.stop()
