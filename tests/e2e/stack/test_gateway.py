"""UC-011 (HTTP/WebSocket client without ROS), UC-014 (camera frames), and the
gateway's share of UC-022 / UC-023, from the tester container over the compose
network, judged against the simulator's ground truth.
"""
import asyncio
import io
import json
import math
import os
import time

import aiohttp
import pytest
from PIL import Image, ImageChops

from e2e import wait_for
from test_motion import rel

GATEWAY = os.environ.get("ROMI_GATEWAY_URL", "http://gateway:8080")
CAMERA = os.environ.get("ROMI_CAMERA_URL", "http://synthcam:8090")


def run(coro):
    return asyncio.run(coro)


async def get_json(path):
    async with aiohttp.ClientSession() as s:
        async with s.get(GATEWAY + path) as r:
            return r.status, await r.json()


async def post(path, body=None):
    async with aiohttp.ClientSession() as s:
        async with s.post(GATEWAY + path, json=body or {}) as r:
            return r.status, await r.json()


def test_uc011_http_state_claim_move_release(robot):
    status, st = run(get_json("/api/state"))
    assert status == 200 and st["link"] == "connected" and st["claimed"] is False
    status, c = run(post("/api/claim", {"owner": "script", "lease_s": 10}))
    assert status == 200 and c["granted"] and c["token"]
    a = robot.truth()
    status, m = run(post("/api/move", {"mode": "body", "distance": 0.3, "cruise": 0.2, "token": c["token"]}))
    assert status == 200 and m["reason"] == "done", m
    assert m["distance"] == pytest.approx(0.3, abs=0.02)
    assert rel(a, robot.settle())[0] == pytest.approx(0.3, abs=0.02)
    # While the script holds the claim, nobody else's goal gets through ...
    status, other = run(post("/api/claim", {"owner": "other"}))
    assert status == 409 and not other["granted"] and other["holder"] == "script"
    # ... go_to works with the token, and release frees the robot.
    a = robot.truth()
    status, g = run(post("/api/go_to", {"frame": "robot", "x": 0.2, "y": 0.1, "speed": 0.2,
                                        "arrive": 0.02, "token": c["token"]}))
    assert status == 200 and g["reason"] == "done", g
    fwd, lat, _ = rel(a, robot.settle())
    assert math.hypot(fwd - 0.2, lat - 0.1) < 0.05
    status, r = run(post("/api/release", {"token": c["token"]}))
    assert status == 200 and r["success"]
    other = run(post("/api/claim", {"owner": "other"}))[1]
    assert other["granted"]
    run(post("/api/release", {"token": other["token"]}))


def test_uc011_http_stop_and_a_move_without_a_token(robot):
    """A move without a token claims for the duration of the request; /api/stop
    needs no token and ends it."""
    async def go():
        async with aiohttp.ClientSession() as s:
            t = asyncio.ensure_future(s.post(GATEWAY + "/api/move",
                                             json={"mode": "body", "distance": 1.5, "cruise": 0.2}))
            for _ in range(300):
                await asyncio.sleep(0.05)
                if robot.truth()["vl"] > 0.1:
                    break
            async with s.post(GATEWAY + "/api/stop") as r:
                assert (await r.json())["success"]
            resp = await t
            return await resp.json()
    out = run(go())
    assert out.get("reason") == "stop", out
    robot.settle()


def test_uc011_websocket_jog_and_uc022_socket_close_stops(robot):
    """A WebSocket client jogs at 15 Hz; when it goes away without a word the
    gateway stops the robot and gives up its claim."""
    async def go():
        samples = []
        async with aiohttp.ClientSession() as s:
            ws = await s.ws_connect(GATEWAY + "/ws/drive")
            hello = json.loads((await ws.receive(timeout=5)).data)
            assert hello["type"] == "hello" and hello["protocol"] == 1
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                await ws.send_json({"type": "jog", "vx": 0.2, "omega": 0.0, "expiry_ms": 250})
                await asyncio.sleep(1 / 15)
                samples.append(robot.truth())
            st = None
            for _ in range(40):                           # a state frame says we are the driver
                m = await ws.receive(timeout=2)
                d = json.loads(m.data)
                if d["type"] == "state" and d["driver"]:
                    st = d
                    break
            assert st is not None and st["claim_owner"] == "gateway"
            await ws.close()                              # the client dies: no stop, no release
        return samples
    a = robot.truth()
    samples = run(go())
    assert max(x["vl"] for x in samples) == pytest.approx(0.2, rel=0.4)
    t0 = time.monotonic()
    wait_for(lambda: abs(robot.truth()["vl"]) < 0.01 and abs(robot.truth()["vr"]) < 0.01, 5, "wheels to stop")
    assert time.monotonic() - t0 < 3.0
    robot.settle()
    assert rel(a, robot.truth())[0] > 0.1
    wait_for(lambda: run(get_json("/api/state"))[1]["claimed"] is False, 10, "the gateway to release its claim")


def test_uc023_gateway_refuses_a_jog_while_another_program_holds_the_robot(robot):
    robot.keep_claim("ros-program", lease=4.0)

    async def go():
        async with aiohttp.ClientSession() as s:
            ws = await s.ws_connect(GATEWAY + "/ws/drive")
            await ws.receive(timeout=5)
            await ws.send_json({"type": "jog", "vx": 0.2, "omega": 0.0, "expiry_ms": 250})
            for _ in range(60):
                d = json.loads((await ws.receive(timeout=5)).data)
                if d["type"] == "error":
                    return d
    a = robot.truth()
    err = run(go())
    assert err["code"] == "claim_refused"
    time.sleep(0.5)
    assert abs(robot.truth()["x"] - a["x"]) < 0.005


def test_uc023_only_one_websocket_drives(robot):
    async def go():
        async with aiohttp.ClientSession() as s:
            w1 = await s.ws_connect(GATEWAY + "/ws/drive")
            w2 = await s.ws_connect(GATEWAY + "/ws/drive")
            await w1.receive(timeout=5)
            await w2.receive(timeout=5)
            await w1.send_json({"type": "jog", "vx": 0.1, "omega": 0.0, "expiry_ms": 250})
            await asyncio.sleep(0.2)
            await w2.send_json({"type": "jog", "vx": 0.1, "omega": 0.0, "expiry_ms": 250})
            err = None
            for _ in range(80):
                d = json.loads((await w2.receive(timeout=5)).data)
                if d["type"] == "error":
                    err = d
                    break
            await w2.send_json({"type": "stop"})          # stop is accepted from every socket
            await w1.close()
            await w2.close()
            return err
    err = run(go())
    assert err["code"] == "not_driver"
    robot.settle()


# --- UC-014: camera ---------------------------------------------------------------

async def mjpeg_frames(url, n, timeout=15.0):
    """Read n JPEG frames from a multipart/x-mixed-replace stream."""
    frames, buf = [], b""
    async with aiohttp.ClientSession() as s:
        async with s.get(url, timeout=aiohttp.ClientTimeout(total=timeout)) as r:
            assert r.status == 200 and "multipart/x-mixed-replace" in r.headers["Content-Type"]
            async for chunk in r.content.iter_chunked(4096):
                buf += chunk
                while True:
                    i = buf.find(b"\xff\xd8")
                    j = buf.find(b"\xff\xd9", i + 2) if i >= 0 else -1
                    if i < 0 or j < 0:
                        break
                    frames.append(buf[i:j + 2])
                    buf = buf[j + 2:]
                if len(frames) >= n:
                    return frames
    return frames


def test_uc014_camera_frames_through_the_gateway(robot, token):
    frames = run(mjpeg_frames(GATEWAY + "/camera.mjpg", 3))
    assert len(frames) >= 3
    img = Image.open(io.BytesIO(frames[0]))
    assert img.size == (320, 240) and img.format == "JPEG"
    # The synthetic camera draws the simulator's true pose: after the robot has
    # driven, the picture is different.
    before = Image.open(io.BytesIO(frames[-1])).convert("RGB")
    from e2e import move_goal
    from romi_interfaces.action import Move
    gh, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=0.3, cruise=0.2))
    robot.result(gh, 30)
    robot.settle()
    time.sleep(0.5)
    after = Image.open(io.BytesIO(run(mjpeg_frames(GATEWAY + "/camera.mjpg", 2))[-1])).convert("RGB")
    assert ImageChops.difference(before, after).getbbox() is not None
    # The source itself serves a single JPEG too.
    async def one():
        async with aiohttp.ClientSession() as s:
            async with s.get(CAMERA + "/frame.jpg") as r:
                return r.status, await r.read()
    status, jpg = run(one())
    assert status == 200 and jpg[:2] == b"\xff\xd8"
