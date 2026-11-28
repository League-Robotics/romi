"""ROS-container test of the bridge node against a fake romi_base, with a
websockets client standing in for the RobotPy program (replaying the frames
recorded from RobotPy 2026.2.2). Skipped where rclpy is missing."""
import asyncio
import json
import os
import socket
import sys
import threading
import time

import pytest

# Isolate from other packages' ROS tests running concurrently under colcon
# (bridge: 140-179; gateway uses 100-139, romi_base 90-99).
os.environ["ROS_DOMAIN_ID"] = str(140 + os.getpid() % 40)

pytest.importorskip("rclpy")

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Joy  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "pure"))
from fake_romi_base import FakeRomiBase  # noqa: E402
from romi_wpilib_bridge.halsim import encode  # noqa: E402

RECORDED = os.path.join(HERE, "..", "pure", "data", "recorded_robotpy_2026.2.2.jsonl")


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_for(pred, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def world():
    rclpy.init()
    port = free_port()
    fake = FakeRomiBase()
    from romi_wpilib_bridge.node import create_node
    bridge = create_node(["--ros-args", "-p", "port:=%d" % port, "-p", "host:=127.0.0.1",
                          "-p", "heartbeat_s:=10.0"])  # aiohttp drops the socket if a pong is >hb/2 late; 0.5 s flaked under load
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(fake)
    ex.add_node(bridge)
    threading.Thread(target=ex.spin, daemon=True).start()
    yield {"fake": fake, "bridge": bridge, "port": port}
    ex.shutdown()
    bridge.shutdown()
    bridge.destroy_node()
    fake.destroy_node()
    rclpy.shutdown()


async def program(port, fake, scenario):
    import websockets
    async with websockets.connect("ws://127.0.0.1:%d/wpilibws" % port) as ws:
        for line in open(RECORDED):
            await ws.send(line.strip())
        await scenario(ws)


def collect(ws, sink):
    async def reader():
        try:
            async for m in ws:
                sink.append(json.loads(m))
        except Exception:
            pass
    return asyncio.ensure_future(reader())


def test_connect_claim_enable_drive_and_release(world):
    fake, port = world["fake"], world["port"]
    got = []

    async def scenario(ws):
        collect(ws, got)
        assert await asyncio.get_running_loop().run_in_executor(
            None, lambda: wait_for(lambda: fake.of("wheel_cmd"), 5))
        # driver-station enabled and encoders flowing back (poll: the encoder
        # echo of a wheel_cmd takes a variable time under load)
        def enc_moving():
            return any(m["type"] == "Encoder" and m["device"] == "0" and m["data"][">count"] > 0 for m in got)
        assert await asyncio.get_running_loop().run_in_executor(None, lambda: wait_for(enc_moving, 5))
        ds = [m for m in got if m["type"] == "DriverStation"]
        assert ds and ds[-1]["data"][">enabled"] is True
        assert [m for m in got if m["type"] == "Gyro"] and [m for m in got if m["type"] == "Accel"]

    asyncio.run(program(port, fake, scenario))
    cmds = [c for c in fake.of("wheel_cmd") if c["accepted"] and c["expiry_ms"] > 1]  # not the final stop
    assert cmds, fake.events
    # recorded program: left +0.5, right -0.5 (inverted); max_wheel_speed 0.5
    assert cmds[-1]["left"] == pytest.approx(0.25) and cmds[-1]["right"] == pytest.approx(0.25)
    assert cmds[-1]["expiry_ms"] == 150
    assert any(c["owner"] == "wpilib" and c["granted"] for c in fake.of("claim"))
    # disconnect: stop and release
    assert wait_for(lambda: fake.of("release"), 3)
    assert fake.of("stop")


def test_refused_claim_reports_disabled_then_enables_when_free(world):
    fake, port = world["fake"], world["port"]
    fake.holder, fake.token, fake.lease_until = "other", "other-token", time.monotonic() + 1e6
    got = []

    async def scenario(ws):
        collect(ws, got)
        await asyncio.sleep(1.5)
        ds = [m for m in got if m["type"] == "DriverStation"]
        assert ds and all(m["data"][">enabled"] is False for m in ds)
        assert not fake.of("wheel_cmd")
        fake.holder = fake.token = None  # the other driver lets go
        assert await asyncio.get_running_loop().run_in_executor(
            None, lambda: wait_for(lambda: fake.of("wheel_cmd"), 4))

    asyncio.run(program(port, fake, scenario))
    assert any(not c["granted"] for c in fake.of("claim"))


def test_leds_and_buttons_and_joystick(world):
    fake, port = world["fake"], world["port"]
    got = []

    async def scenario(ws):
        collect(ws, got)
        await asyncio.sleep(0.5)
        fake.buttons = [1, 0, 0]
        j = Joy()
        j.axes, j.buttons = [0.25, -0.5], [1]
        fake.joy_pub.publish(j)
        await asyncio.sleep(0.15)
        fake.joy_pub.publish(j)
        await asyncio.sleep(0.7)

    asyncio.run(program(port, fake, scenario))
    leds = fake.of("leds")
    assert leds and leds[0]["mask"] == 0x07           # recorded program drives DIO 1-3 as outputs
    assert any(m["type"] == "DIO" and m["device"] == "0" and m["data"]["<>value"] is True for m in got)
    stick = [m for m in got if m["type"] == "Joystick"]
    assert stick and stick[-1]["data"][">axes"] == [0.25, -0.5]


def test_disable_via_service_stops(world):
    from std_srvs.srv import SetBool
    fake, bridge, port = world["fake"], world["bridge"], world["port"]
    cli = fake.create_client(SetBool, "/romi_wpilib_bridge/enable")

    async def scenario(ws):
        collect(ws, [])
        assert await asyncio.get_running_loop().run_in_executor(
            None, lambda: wait_for(lambda: fake.of("wheel_cmd"), 5))
        assert cli.wait_for_service(2.0)
        n_stops = len(fake.of("stop"))
        r = SetBool.Request()
        r.data = False
        cli.call_async(r)
        assert await asyncio.get_running_loop().run_in_executor(
            None, lambda: wait_for(lambda: len(fake.of("stop")) > n_stops, 3))
        n = len(fake.of("wheel_cmd"))
        await asyncio.sleep(0.4)
        assert len(fake.of("wheel_cmd")) <= n + 1  # nothing is resent while disabled

    asyncio.run(program(port, fake, scenario))
