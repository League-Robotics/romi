"""The real-time process with the bench program (echo, motors, Hal probe):
pty I/O in both directions and every fault injected over the control channel."""
import time

import pytest

from romi_simtools import SimError


def echo(port, data, timeout=1.0):
    port.drain(0.02)
    port.write(data)
    return port.read_exactly(len(data), timeout)


@pytest.mark.parametrize("which", ["usb", "uart"])
def test_bytes_reach_the_hal_and_come_back(romi_sim_bench, which):
    port = romi_sim_bench.open_port(which)
    payload = bytes(range(256)) * 2
    assert echo(port, payload) == payload  # every byte value, both directions


def test_each_port_is_separate(romi_sim_bench):
    usb = romi_sim_bench.open_port("usb")
    uart = romi_sim_bench.open_port("uart")
    usb.write(b"usb-only")
    assert usb.read_exactly(8) == b"usb-only"
    assert uart.read_for(0.1) == b""


def test_no_listener_never_blocks(romi_sim_bench):
    sim = romi_sim_bench
    # Bytes in while nobody reads the echo, then nobody has the port open.
    port = sim.open_port("usb")
    port.write(b"x" * 20000)
    port.close()
    time.sleep(0.2)
    s1 = sim.state()["steps"]
    time.sleep(0.2)
    st = sim.state()  # the control channel still answers
    assert st["steps"] > s1  # the loop is still running
    # and an untouched port with traffic from the robot side (echo of a
    # re-opened port's data) still works afterwards
    port2 = sim.open_port("usb")
    port2.drain(0.5)  # a kernel may still hold echoed bytes nobody read
    assert echo(port2, b"ok", 2.0) == b"ok"


def test_corrupt_rx_and_tx(romi_sim_bench):
    sim = romi_sim_bench
    port = sim.open_port("usb")
    data = b"\x55" * 200
    sim.inject_corrupt("usb", "rx", 1.0)
    got = echo(port, data)
    assert len(got) == 200
    for b in got:
        d = b ^ 0x55
        assert d and d & (d - 1) == 0  # exactly one flipped bit
    sim.inject_corrupt("usb", "rx", 0.0)
    assert echo(port, data) == data
    sim.inject_corrupt("usb", "tx", 1.0)
    assert echo(port, data) != data
    sim.inject_corrupt("usb", "tx", 0.0)
    # a moderate rate corrupts about that share of bytes
    sim.inject_corrupt("usb", "both", 0.05)
    big = bytes(2000)
    port.write(big)
    got = port.read_exactly(2000, 3.0)
    bad = sum(1 for b in got if b)
    assert 2000 * 0.05 * 0.5 < bad < 2000 * 0.05 * 2 * 2  # two passes through the faulty path
    # corrupting one port leaves the other alone
    sim.faults_clear()
    sim.inject_corrupt("uart", "both", 1.0)
    assert echo(port, data) == data


def test_drop(romi_sim_bench):
    sim = romi_sim_bench
    port = sim.open_port("uart")
    sim.inject_drop("uart", "rx", 1.0)
    port.write(b"gone")
    assert port.read_for(0.2) == b""
    sim.inject_drop("uart", "rx", 0.0)
    assert echo(port, b"back") == b"back"
    sim.inject_drop("uart", "tx", 0.5)
    port.write(bytes(1000))
    got = port.read_for(0.5)
    assert 300 < len(got) < 700


def test_link_close_and_open(romi_sim_bench):
    sim = romi_sim_bench
    port = sim.open_port("usb")
    other = sim.open_port("uart")
    assert echo(port, b"a") == b"a"
    sim.inject_link_close("usb")
    ev = sim.wait_event("link", port="usb")
    assert ev["state"] == "closed"
    time.sleep(0.1)
    assert port.is_hung_up()  # the host side sees the hangup / I/O error
    assert echo(other, b"b") == b"b"  # the other link is untouched
    sim.inject_link_open("usb")
    assert sim.wait_event("link", port="usb")["state"] == "open"
    port.close()
    again = sim.open_port("usb")  # same path, new pty
    assert echo(again, b"c", 2.0) == b"c"


def test_stall(romi_sim_bench):
    sim = romi_sim_bench
    sim.inject_stall("left", True)
    sim.set_motors(600, 600)
    time.sleep(0.6)
    st = sim.state()
    assert st["vl"] == 0
    assert st["bench"]["enc_l"] == 0
    assert st["bench"]["enc_r"] > 100
    assert st["yaw"] > 0.05
    sim.inject_stall("left", False)
    time.sleep(0.4)
    assert sim.state()["vl"] > 0.1


def test_slip(romi_sim_bench, romi_sim_factory):
    ref = romi_sim_factory(program="bench")
    slip = romi_sim_bench
    slip.inject_slip("both", 0.4)
    for s in (ref, slip):
        s.set_motors(600, 600)
    time.sleep(1.0)
    a, b = ref.state(), slip.state()
    # same encoder counts (the wheels turn the same), but the robot went less far
    assert b["bench"]["enc_l"] == pytest.approx(a["bench"]["enc_l"], rel=0.25)
    assert b["x"] < a["x"] * 0.6
    assert b["x"] > 0.1
    with pytest.raises(SimError):
        slip.inject_slip("left", 1.5)


def test_push(romi_sim_bench):
    sim = romi_sim_bench
    feed = sim.truth_feed(100)
    x0 = sim.state()["x"]
    sim.inject_push(vx=0.5, omega=1.0, duration_ms=30)
    time.sleep(0.6)
    st = sim.state()
    assert st["x"] - x0 > 0.03
    assert st["yaw"] > 0.05
    assert st["bench"]["enc_l"] == 0 and st["bench"]["enc_r"] == 0
    assert feed.collect(0.2)[-1]["x"] > x0 + 0.03  # the feed shows the push too


def test_battery_sag(romi_sim_bench):
    sim = romi_sim_bench
    sim.set_motors(800, 800)
    time.sleep(0.7)
    v_full = sim.state()["vl"]
    sim.inject_battery(5000)
    time.sleep(0.7)
    st = sim.state()
    assert st["battery_mv"] == 5000
    assert st["bench"]["battery_mv"] == 5000
    assert st["vl"] == pytest.approx(v_full * 5000 / 7500, rel=0.05)


def test_buttons(romi_sim_bench):
    romi_sim_bench.inject_buttons(0b101)
    time.sleep(0.1)
    assert romi_sim_bench.state()["bench"]["buttons"] == 5


def test_imu_fail(romi_sim_bench):
    sim = romi_sim_bench
    time.sleep(0.1)
    assert sim.state()["bench"]["imu_ok"] is True
    sim.inject_imu_fail(True)
    time.sleep(0.1)
    assert sim.state()["bench"]["imu_ok"] is False
    sim.inject_imu_fail(False)
    time.sleep(0.1)
    assert sim.state()["bench"]["imu_ok"] is True


def test_loop_delay(romi_sim_bench):
    sim = romi_sim_bench

    def rate():
        s0 = sim.state()["steps"]
        t0 = time.monotonic()
        time.sleep(0.5)
        return (sim.state()["steps"] - s0) / (time.monotonic() - t0)

    fast = rate()
    sim.inject_loop_delay(20)
    slow = rate()
    assert fast > 200
    assert slow < 60  # at most one iteration per ~21 ms
    sim.inject_loop_delay(0)
    assert rate() > 200


def test_loop_hang(romi_sim_bench):
    sim = romi_sim_bench
    sim.set_motors(500, 500)
    time.sleep(0.2)
    sim.inject_loop_hang(500)
    time.sleep(0.1)
    s1 = sim.state()
    time.sleep(0.2)
    s2 = sim.state()
    assert s2["steps"] == s1["steps"]  # the firmware is not being called
    assert s2["t"] > s1["t"]            # but time and the plant go on
    time.sleep(0.5)
    assert sim.state()["steps"] > s2["steps"]  # and it resumes


def test_faults_clear(romi_sim_bench):
    sim = romi_sim_bench
    port = sim.open_port("usb")
    sim.inject_drop("usb", "both", 1.0)
    sim.inject_imu_fail(True)
    sim.inject_loop_delay(50)
    sim.faults_clear()
    st = sim.state()
    assert st["imu_fail"] is False and st["loop_delay_ms"] == 0
    assert echo(port, b"fine") == b"fine"


def test_truth_feed_rate_and_fields(romi_sim_bench):
    sim = romi_sim_bench
    sim.set_motors(600, 600)
    feed = sim.truth_feed(rate_hz=20)
    events = feed.collect(1.5)
    assert 22 <= len(events) <= 36, len(events)
    for ev in events:
        assert set(ev) == {"event", "t", "x", "y", "yaw", "vl", "vr"}
    dts = [b["t"] - a["t"] for a, b in zip(events, events[1:])]
    assert 0.04 < sum(dts) / len(dts) < 0.06  # 20 Hz
    assert events[-1]["x"] > events[0]["x"]    # the robot is driving
    assert events[-1]["vl"] > 0.1
    # the feed is per connection: unsubscribing stops it
    feed._conn.send({"id": 9, "cmd": "subscribe", "truth": False})
    while feed._conn.readline(0.3) is not None:  # drain what was in flight
        pass
    assert feed.collect(0.3) == []
    assert sim.state()["t"] > 0  # the control connection never subscribed


def test_reset_restarts_plant(romi_sim_bench):
    sim = romi_sim_bench
    sim.set_motors(600, 600)
    time.sleep(0.5)
    assert sim.state()["x"] > 0.05
    sim.reset()
    st = sim.state()
    assert st["x"] == 0 and st["yaw"] == 0 and st["t"] < 0.1
    assert st["battery_mv"] == 7500
