import asyncio
import json
import os
import sys

import aiohttp
import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

sys.path.insert(0, os.path.dirname(__file__))
from gw_fake_backend import FakeBackend  # noqa: E402
from romi_web_gateway.app import Gateway

REPO_WEB = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "web"))


async def make(backend=None, **kw):
    backend = backend or FakeBackend()
    kw.setdefault("web_root", REPO_WEB)
    gw = Gateway(backend, **kw)
    client = TestClient(TestServer(gw.make_app()))
    await client.start_server()
    return gw, backend, client


@pytest.fixture
async def env():
    gw, be, client = await make()
    yield gw, be, client
    await client.close()


async def recv_until(ws, type_, timeout=2.0):
    end = asyncio.get_event_loop().time() + timeout
    while True:
        m = await asyncio.wait_for(ws.receive_json(), max(0.01, end - asyncio.get_event_loop().time()))
        if m["type"] == type_:
            return m


JOG = {"type": "jog", "vx": 0.2, "omega": 0.0, "expiry_ms": 200}


async def test_ws_hello_and_state(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    h = await ws.receive_json()
    assert h == {"type": "hello", "protocol": 1, "expiry_max_ms": 1000, "camera": False}
    st = await recv_until(ws, "state")
    assert st["link"] == "connected" and st["driver"] is False and st["battery_v"] == 7.31
    assert st["odom"]["x"] == 0.12
    await ws.close()


async def test_jog_publishes_with_gateway_token_and_becomes_driver(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(JOG)
    st = None
    for _ in range(50):
        st = await recv_until(ws, "state")
        if st["driver"]:
            break
    assert st["driver"] is True
    assert len(be.drives) == 1
    d = be.drives[0]
    assert d["vx"] == 0.2 and d["expiry_ms"] == 200 and d["claim_token"].startswith("tok-")
    assert be.calls[0] == ("claim", {"owner": "gateway", "lease_s": 3.0, "token": ""})
    await ws.send_json(JOG)
    await ws.send_json(JOG)
    await asyncio.sleep(0.05)
    assert len(be.drives) == 3
    assert be.names().count("claim") == 1  # lease renewed only when due
    await ws.close()


async def test_jog_with_client_token_does_not_claim(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(dict(JOG, token="mine"))
    await asyncio.sleep(0.05)
    assert be.drives[0]["claim_token"] == "mine" and "claim" not in be.names()
    await ws.close()


async def test_second_socket_is_not_driver(env):
    gw, be, c = env
    a, b = await c.ws_connect("/ws/drive"), await c.ws_connect("/ws/drive")
    await a.send_json(JOG)
    await asyncio.sleep(0.05)
    await b.send_json(JOG)
    e = await recv_until(b, "error")
    assert e["code"] == "not_driver"
    assert len(be.drives) == 1
    # safety messages are accepted from the non-driver
    await b.send_json({"type": "stop"})
    await asyncio.sleep(0.05)
    assert "stop" in be.names()
    await b.send_json({"type": "estop"})
    await asyncio.sleep(0.05)
    assert "estop" in be.names()
    await a.close(); await b.close()


async def test_driver_role_transfers_after_close(env):
    gw, be, c = env
    a, b = await c.ws_connect("/ws/drive"), await c.ws_connect("/ws/drive")
    await a.send_json(JOG)
    await asyncio.sleep(0.05)
    await a.close()
    await asyncio.sleep(0.1)
    await b.send_json(JOG)
    await asyncio.sleep(0.1)
    assert len(be.drives) == 2
    await b.close()


async def test_release_gives_up_role_and_claim(env):
    gw, be, c = env
    a, b = await c.ws_connect("/ws/drive"), await c.ws_connect("/ws/drive")
    await a.send_json(JOG)
    await asyncio.sleep(0.05)
    await a.send_json({"type": "release"})
    await asyncio.sleep(0.05)
    assert gw.driver is None and be.holder is None and "release" in be.names()
    await b.send_json(JOG)
    await asyncio.sleep(0.05)
    assert len(be.drives) == 2
    await a.close(); await b.close()


async def test_close_socket_stops_and_releases(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(JOG)
    await asyncio.sleep(0.05)
    await ws.close()
    await asyncio.sleep(0.15)
    assert "stop" in be.names() and "release" in be.names()
    assert gw.driver is None and be.holder is None


async def test_silence_stops_after_twice_expiry(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(dict(JOG, expiry_ms=100))   # watchdog: max(0.2, 0.4) = 0.4 s
    await asyncio.sleep(0.2)
    assert "stop" not in be.names() and gw.driver is not None
    await asyncio.sleep(0.5)
    assert "stop" in be.names() and "release" in be.names() and gw.driver is None
    n = len(be.drives)
    await asyncio.sleep(0.1)
    assert len(be.drives) == n   # nothing more is published
    await ws.close()


async def test_steady_jogs_keep_driver(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    for _ in range(12):
        await ws.send_json(dict(JOG, expiry_ms=100))
        await asyncio.sleep(0.08)
    assert "stop" not in be.names() and gw.driver is not None
    await ws.close()


async def test_claim_refused(env):
    gw, be, c = env
    be.refuse_claims = True
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(JOG)
    e = await recv_until(ws, "error")
    assert e["code"] == "claim_refused" and be.drives == [] and gw.driver is None
    await ws.close()


async def test_not_connected_and_estopped(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    be.status["link"] = 0
    await ws.send_json(JOG)
    assert (await recv_until(ws, "error"))["code"] == "not_connected"
    be.status["link"] = 3
    be.status["estop"] = True
    await asyncio.sleep(ws and 0.6)   # past the error rate limit
    await ws.send_json(JOG)
    assert (await recv_until(ws, "error"))["code"] == "estopped"
    assert be.drives == []
    await ws.close()


async def test_bad_messages(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_str("garbage")
    assert (await recv_until(ws, "error"))["code"] == "bad_message"
    await asyncio.sleep(0.6)
    await ws.send_json({"type": "jog", "vx": 1, "omega": 0, "expiry_ms": 5})
    assert (await recv_until(ws, "error"))["code"] == "bad_message"
    await asyncio.sleep(0.6)
    await ws.send_json({"type": "dance"})
    assert (await recv_until(ws, "error"))["code"] == "bad_message"
    assert be.drives == []
    await ws.close()


async def test_joy_from_any_socket_without_motion_role(env):
    gw, be, c = env
    a, b = await c.ws_connect("/ws/drive"), await c.ws_connect("/ws/drive")
    await a.send_json(JOG)
    await asyncio.sleep(0.05)
    await b.send_json({"type": "joy", "axes": [0.5, -0.5], "buttons": [1, 0]})
    await asyncio.sleep(0.05)
    assert be.joys == [{"axes": [0.5, -0.5], "buttons": [1, 0]}]
    assert gw.driver is not None
    await a.close(); await b.close()


async def test_bump_broadcast(env):
    gw, be, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.receive_json()
    be.emit_bump(kind=1, count=2, peak=-30)
    assert await recv_until(ws, "bump") == {"type": "bump", "kind": "skid", "count": 2, "peak": -30}
    await ws.close()


async def test_http_state_claim_release(env):
    gw, be, c = env
    r = await c.get("/api/state")
    s = await r.json()
    assert r.status == 200 and s["driver"] is False and s["link"] == "connected"
    r = await c.post("/api/claim", json={"owner": "script", "lease_s": 10})
    j = await r.json()
    assert r.status == 200 and j["granted"] and j["token"] and j["holder"] == "script"
    r2 = await c.post("/api/claim", json={"owner": "other"})
    j2 = await r2.json()
    assert r2.status == 409 and j2["granted"] is False
    r3 = await c.post("/api/claim", json={"owner": "script", "token": j["token"]})
    assert r3.status == 200
    r4 = await c.post("/api/release", json={"token": j["token"]})
    assert (await r4.json()) == {"success": True, "message": ""}


async def test_http_move_claims_for_duration(env):
    gw, be, c = env
    r = await c.post("/api/move", json={"mode": "body", "distance": 0.5})
    j = await r.json()
    assert r.status == 200 and j == {"reason": "done", "message": "", "distance": 0.5, "rotation": 0.0}
    assert be.names() == ["claim", "move", "release"]
    goal = be.calls[1][1]
    assert goal["distance"] == 0.5 and goal["claim_token"].startswith("tok-")
    assert be.holder is None


async def test_http_move_with_token_and_refused(env):
    gw, be, c = env
    r = await c.post("/api/move", json={"distance": 1, "token": "abc"})
    assert r.status == 200 and be.names() == ["move"] and be.calls[0][1]["claim_token"] == "abc"
    be.refuse_claims = True
    r = await c.post("/api/move", json={"distance": 1})
    j = await r.json()
    assert r.status == 409 and j["error"] == "claim_refused"


async def test_http_go_to(env):
    gw, be, c = env
    r = await c.post("/api/go_to", json={"frame": "world", "x": 1.0, "y": 0.5})
    j = await r.json()
    assert r.status == 200 and j["reason"] == "done" and j["x"] == 1.0 and j["y"] == 0.5


async def test_http_errors(env):
    gw, be, c = env
    r = await c.post("/api/move", data="notjson", headers={"Content-Type": "application/json"})
    assert r.status == 400 and (await r.json())["error"] == "bad_request"
    r = await c.post("/api/move", json={"mode": "x"})
    assert r.status == 400
    be.down = True
    r = await c.post("/api/stop")
    assert r.status == 503 and (await r.json())["error"] == "unavailable"


async def test_http_stop_estop_clear(env):
    gw, be, c = env
    for n in ("stop", "estop", "estop_clear"):
        r = await c.post("/api/" + n)
        assert r.status == 200 and (await r.json())["success"] is True
    assert be.names() == ["stop", "estop", "estop_clear"]


async def test_camera_503_without_url(env):
    gw, be, c = env
    r = await c.get("/camera.mjpg")
    assert r.status == 503 and r.content_type == "text/plain" and await r.text() == "no camera"


async def test_camera_503_unreachable():
    gw, be, c = await make(camera_url="http://127.0.0.1:1/camera.mjpg")
    try:
        r = await c.get("/camera.mjpg")
        assert r.status == 503 and await r.text() == "no camera"
        ws = await c.ws_connect("/ws/drive")
        assert (await ws.receive_json())["camera"] is True
        await ws.close()
    finally:
        await c.close()


async def test_camera_proxy():
    boundary = "frame"

    async def cam(request):
        resp = web.StreamResponse(headers={"Content-Type": "multipart/x-mixed-replace; boundary=" + boundary})
        await resp.prepare(request)
        for i in range(3):
            await resp.write(("--%s\r\nContent-Type: image/jpeg\r\nContent-Length: 4\r\n\r\nJPG%d\r\n" % (boundary, i)).encode())
        await resp.write_eof()
        return resp

    app = web.Application()
    app.router.add_get("/camera.mjpg", cam)
    src = TestServer(app)
    await src.start_server()
    gw, be, c = await make(camera_url=str(src.make_url("/camera.mjpg")))
    try:
        r = await c.get("/camera.mjpg")
        body = await r.read()
        assert r.status == 200 and r.headers["Content-Type"].startswith("multipart/x-mixed-replace")
        assert b"JPG0" in body and b"JPG2" in body
    finally:
        await c.close()
        await src.close()


async def test_static_pages(env):
    gw, be, c = env
    for path, ctype in [("/", "text/html"), ("/drive.html", "text/html"), ("/index.html", "text/html"),
                        ("/js/drive_stream.js", "javascript"), ("/js/connection.js", "javascript"),
                        ("/js/gamepad.js", "javascript"), ("/style.css", "text/css")]:
        r = await c.get(path)
        assert r.status == 200, path
        assert ctype in r.headers["Content-Type"], path
    assert (await c.get("/nope.html")).status == 404
    assert (await c.get("/api/nothing")).status == 404
    assert (await c.get("/../README.md")).status == 404
