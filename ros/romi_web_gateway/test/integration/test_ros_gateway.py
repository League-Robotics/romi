"""Gateway node against a fake romi_base, inside the ROS container.
A WebSocket/HTTP client drives the aiohttp app; assertions are on the ROS
messages the fake base receives."""
import asyncio
import os
import threading
import time

import pytest

# colcon runs several packages' tests concurrently, each with a fake romi_base on
# the same /romi/* names: give this process its own DDS domain (gateway: 100-139).
os.environ["ROS_DOMAIN_ID"] = str(100 + os.getpid() % 40)

rclpy = pytest.importorskip("rclpy")

from aiohttp.test_utils import TestClient, TestServer  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from romi_interfaces.action import GoTo, Move  # noqa: E402
from romi_interfaces.msg import Bump, DriveCommand, RomiStatus  # noqa: E402
from romi_interfaces.srv import Claim, Release  # noqa: E402
from sensor_msgs.msg import BatteryState, Joy  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from romi_web_gateway.app import Gateway  # noqa: E402
from romi_web_gateway.ros_backend import RosBackend  # noqa: E402

WEB = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "..", "web"))


class FakeBase(Node):
    """Stands in for romi_base: topics, services and actions of spec section 6."""

    def __init__(self):
        super().__init__("fake_romi_base")
        self.drives, self.joys, self.calls, self.moves, self.go_tos = [], [], [], [], []
        self.holder = None
        self.status = RomiStatus()
        self.status.link = RomiStatus.LINK_CONNECTED
        self.status.device_name = "robot-1"
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(RomiStatus, "/romi/status", latched)
        self.odom_pub = self.create_publisher(Odometry, "/romi/odom", qos_profile_sensor_data)
        self.batt_pub = self.create_publisher(BatteryState, "/romi/battery", qos_profile_sensor_data)
        self.bump_pub = self.create_publisher(Bump, "/romi/bump", qos_profile_sensor_data)
        self.create_subscription(DriveCommand, "/romi/drive", self.drives.append, 10)
        self.create_subscription(Joy, "/romi/joy", self.joys.append, 10)
        self.create_service(Claim, "/romi/claim", self.on_claim)
        self.create_service(Release, "/romi/release", self.on_release)
        for n in ("stop", "estop", "estop_clear"):
            self.create_service(Trigger, "/romi/" + n, lambda rq, rs, n=n: self.on_trigger(n, rs))
        ActionServer(self, Move, "/romi/move", self.on_move)
        ActionServer(self, GoTo, "/romi/go_to", self.on_go_to)
        self.publish_status()
        self.create_timer(0.05, self.publish_sensors)

    def publish_status(self):
        self.status.claimed = self.holder is not None
        self.status.claim_owner = self.holder[0] if self.holder else ""
        self.status_pub.publish(self.status)

    def publish_sensors(self):
        o = Odometry()
        o.pose.pose.position.x = 0.12
        o.pose.pose.orientation.z = 0.0
        o.pose.pose.orientation.w = 1.0
        o.twist.twist.linear.x = 0.2
        self.odom_pub.publish(o)
        b = BatteryState()
        b.voltage = 7.5
        self.batt_pub.publish(b)

    def on_claim(self, rq, rs):
        self.calls.append("claim")
        if self.holder and self.holder[1] != rq.token:
            rs.granted, rs.holder, rs.message = False, self.holder[0], "held"
        else:
            tok = rq.token or "T-%s" % rq.owner
            self.holder = (rq.owner, tok)
            rs.granted, rs.token, rs.holder = True, tok, rq.owner
            rs.lease_expires.sec = int(time.time()) + 10
        self.publish_status()
        return rs

    def on_release(self, rq, rs):
        self.calls.append("release")
        ok = bool(self.holder and self.holder[1] == rq.token)
        if ok:
            self.holder = None
        rs.success = ok
        self.publish_status()
        return rs

    def on_trigger(self, name, rs):
        self.calls.append(name)
        if name == "estop":
            self.status.estop = True
        if name == "estop_clear":
            self.status.estop = False
        self.publish_status()
        rs.success = True
        return rs

    def on_move(self, gh):
        self.moves.append(gh.request)
        gh.succeed()
        r = Move.Result()
        r.reason = Move.Goal.REASON_DONE if gh.request.claim_token else Move.Goal.REASON_REJECTED
        r.distance, r.rotation = float(gh.request.distance), 0.0
        return r

    def on_go_to(self, gh):
        self.go_tos.append(gh.request)
        gh.succeed()
        r = GoTo.Result()
        r.reason, r.x, r.y = GoTo.Goal.REASON_DONE, gh.request.x, gh.request.y
        return r


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    base = FakeBase()
    gw_node = Node("romi_web_gateway_under_test")
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(base)
    ex.add_node(gw_node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    backend = RosBackend(gw_node)
    # DDS discovery in a fresh process can take a moment: wait for the fake base
    for c in [backend._claim, backend._release, *backend._triggers.values()]:
        assert c.wait_for_service(timeout_sec=10.0)
    assert backend._move.wait_for_server(timeout_sec=10.0) and backend._go_to.wait_for_server(timeout_sec=10.0)
    yield base, backend
    ex.shutdown()
    base.destroy_node()
    gw_node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
async def env(ros):
    base, backend = ros
    base.drives.clear(); base.joys.clear(); base.calls.clear(); base.moves.clear(); base.go_tos.clear()
    base.holder = None
    base.status.estop = False
    base.publish_status()
    gw = Gateway(backend, web_root=WEB)
    client = TestClient(TestServer(gw.make_app()))
    await client.start_server()
    yield base, gw, client
    await client.close()
    await asyncio.gather(*list(gw._cleanups), return_exceptions=True)   # late stop/release of this test


async def until(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        await asyncio.sleep(0.02)
    return False


async def recv_type(ws, type_, timeout=3.0):
    end = time.monotonic() + timeout
    while True:
        m = await asyncio.wait_for(ws.receive_json(), max(0.05, end - time.monotonic()))
        if m["type"] == type_:
            return m


JOG = {"type": "jog", "vx": 0.2, "omega": 0.1, "expiry_ms": 200}


async def test_state_frames_from_ros(env):
    base, gw, c = env
    ws = await c.ws_connect("/ws/drive")
    assert (await ws.receive_json())["type"] == "hello"
    for _ in range(100):
        st = await recv_type(ws, "state")
        if st["battery_v"] is not None and st["odom"]["x"] is not None:
            break
    assert st["link"] == "connected" and st["device_name"] == "robot-1"
    assert st["battery_v"] == pytest.approx(7.5) and st["odom"]["x"] == pytest.approx(0.12)
    assert st["odom"]["vx"] == pytest.approx(0.2) and st["odom"]["yaw"] == pytest.approx(0.0)
    r = await c.get("/api/state")
    assert (await r.json())["driver"] is False
    await ws.close()


async def test_jog_publishes_drive_with_gateway_token(env):
    base, gw, c = env
    ws = await c.ws_connect("/ws/drive")
    for _ in range(5):
        await ws.send_json(JOG)
        await asyncio.sleep(0.066)
    assert await until(lambda: len(base.drives) >= 5)
    d = base.drives[0]
    assert d.vx == pytest.approx(0.2) and d.omega == pytest.approx(0.1) and d.expiry_ms == 200
    assert d.claim_token == "T-gateway" and base.holder[0] == "gateway"
    assert base.calls.count("claim") == 1
    await ws.close()


async def test_drop_connection_stops_and_releases(env):
    base, gw, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(JOG)
    assert await until(lambda: base.drives and base.holder)
    await ws.close()
    ok = await until(lambda: "stop" in base.calls and base.holder is None)
    assert ok
    assert "release" in base.calls


async def test_silence_stops_and_releases(env):
    base, gw, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(JOG)
    assert await until(lambda: base.drives)
    n = len(base.drives)
    assert await until(lambda: "stop" in base.calls, timeout=2.0)
    assert await until(lambda: base.holder is None)
    await asyncio.sleep(0.2)
    assert len(base.drives) == n
    await ws.close()


async def test_second_socket_refused_and_stop_estop_pass_through(env):
    base, gw, c = env
    a, b = await c.ws_connect("/ws/drive"), await c.ws_connect("/ws/drive")
    await a.send_json(JOG)
    assert await until(lambda: base.drives)
    await b.send_json(JOG)
    assert (await recv_type(b, "error"))["code"] == "not_driver"
    await b.send_json({"type": "estop"})
    assert await until(lambda: "estop" in base.calls)
    await a.close(); await b.close()


async def test_claim_refused_when_held_elsewhere(env):
    base, gw, c = env
    r = await c.post("/api/claim", json={"owner": "script", "lease_s": 10})
    j = await r.json()
    assert r.status == 200 and j["granted"] and j["token"] == "T-script" and j["lease_expires"] > time.time()
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json(JOG)
    assert (await recv_type(ws, "error"))["code"] == "claim_refused"
    assert base.drives == []
    await ws.close()


async def test_joy_published(env):
    base, gw, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.send_json({"type": "joy", "axes": [0.5, -1.0], "buttons": [1, 0, 1]})
    assert await until(lambda: base.joys)
    assert list(base.joys[0].axes) == [0.5, -1.0] and list(base.joys[0].buttons) == [1, 0, 1]
    await ws.close()


async def test_bump_forwarded(env):
    base, gw, c = env
    ws = await c.ws_connect("/ws/drive")
    await ws.receive_json()
    m = Bump()
    m.kind, m.count, m.peak = Bump.KIND_SKID, 4, -77
    for _ in range(20):          # best-effort: publish until the subscription is matched
        base.bump_pub.publish(m)
        try:
            b = await recv_type(ws, "bump", timeout=0.2)
            break
        except asyncio.TimeoutError:
            continue
    assert b == {"type": "bump", "kind": "skid", "count": 4, "peak": -77}
    await ws.close()


async def test_http_move_and_go_to(env):
    base, gw, c = env
    r = await c.post("/api/move", json={"mode": "body", "distance": 0.5, "cruise": 0.2})
    j = await r.json()
    assert r.status == 200 and j["reason"] == "done" and j["distance"] == pytest.approx(0.5)
    assert base.moves[0].claim_token == "T-gateway-http" and base.moves[0].cruise == pytest.approx(0.2)
    assert await until(lambda: base.holder is None)
    r = await c.post("/api/go_to", json={"frame": "world", "x": 1.0, "y": 0.25, "token": "mine"})
    j = await r.json()
    assert j["reason"] == "done" and j["x"] == pytest.approx(1.0)
    assert base.go_tos[0].frame == GoTo.Goal.FRAME_WORLD and base.go_tos[0].claim_token == "mine"


async def test_http_stop_estop_clear(env):
    base, gw, c = env
    for n in ("stop", "estop", "estop_clear"):
        r = await c.post("/api/" + n)
        assert r.status == 200 and (await r.json())["success"]
    assert base.calls == ["stop", "estop", "estop_clear"]


async def test_serves_pages(env):
    base, gw, c = env
    for p in ("/", "/drive.html", "/js/connection.js"):
        assert (await c.get(p)).status == 200
