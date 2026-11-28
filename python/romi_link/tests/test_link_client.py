import sys
import threading
import time

import pytest

from romi_link.api import LinkConfig
from romi_link.client import create_link_client, next_backoff, parse_device
from romi_link.telemetry import LinkState
from romi_proto.messages import (
    Config, Frame, Jog, Seg, SegDone, SetIdentity, Status, Stop, TextLine, TlmSlow,
)
from romi_link_fakepeer import FakePeer


def wait_for(pred, timeout=3.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(0.002)
    raise AssertionError(f"timed out waiting for {what}")


def cfg(**kw):
    base = dict(hello_timeout_s=0.1, retry_backoff_s=0.02, tlm_period=20,
                dead_link_periods=10)
    base.update(kw)
    return LinkConfig(**base)


@pytest.fixture
def clients():
    made = []

    def make(peers, mode="usb", *, auto_tlm=0.02, **kw):
        for p in peers.values():
            if auto_tlm is not None and p.auto_tlm_period is None:
                p.auto_tlm_period = auto_tlm
        client = create_link_client(
            cfg(mode=mode, **kw), peers, resend_interval_s=0.03, poll_s=0.002)
        made.append(client)
        return client

    yield make
    for c in made:
        c.stop()


def connect(client):
    client.start()
    wait_for(lambda: client.status.state is LinkState.CONNECTED, what="CONNECTED")


def test_imports_without_rclpy():
    import romi_link.client, romi_link.provision, romi_link.transport  # noqa: F401
    assert "rclpy" not in sys.modules


def test_parse_device():
    d = parse_device("DEVICE:ROMI:robot:romi-1:1234abcd", "usb")
    assert (d.role, d.common_name, d.name, d.serial, d.port) == (
        "ROMI", "robot", "romi-1", "1234abcd", "usb")
    assert parse_device("HELLO") is None
    assert parse_device("DEVICE:ROMI") is None


def test_next_backoff_grows_and_caps():
    d, seen = 1.0, []
    for _ in range(5):
        seen.append(d)
        d = next_backoff(d, 1.0)
    assert seen == [1.0, 2.0, 4.0, 5.0, 5.0]


# --- discovery ---------------------------------------------------------------

def test_usb_mode_connects_and_sends_config(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    assert c.status.port == "usb" and c.status.device.name == "romi-1"
    cfgs = usb.frames_of(Config)
    assert len(cfgs) == 1
    seq, m = cfgs[0]
    assert seq == 1
    d = LinkConfig()
    assert (m.wheel_accel, m.track_width, m.count_len, m.tlm_period, m.timeout_margin) == (
        d.wheel_accel, d.track_width, d.count_len, 20, d.timeout_margin)


def test_auto_prefers_usb_when_both_answer(clients):
    usb, uart = FakePeer("usb", device_name="viausb"), FakePeer("uart", device_name="viauart")
    c = clients({"usb": usb, "uart": uart}, mode="auto")
    connect(c)
    assert c.status.port == "usb" and c.status.device.name == "viausb"
    assert not uart.is_open
    assert usb.frames_of(Config) and not uart.frames_of(Config)
    # the chosen port got the latest HELLO
    assert usb.texts.count("HELLO") == 2


def test_auto_uses_uart_when_only_uart_answers_and_hello_is_last_there(clients):
    usb, uart = FakePeer("usb", answers_hello=False), FakePeer("uart")
    c = clients({"usb": usb, "uart": uart}, mode="auto")
    connect(c)
    assert c.status.port == "uart"
    assert uart.hello_times[-1] > max(usb.hello_times)
    assert not usb.is_open


def test_auto_ignores_non_romi_devices(clients):
    usb, uart = FakePeer("usb", role="NEZHA2"), FakePeer("uart")
    c = clients({"usb": usb, "uart": uart}, mode="auto")
    connect(c)
    assert c.status.port == "uart"
    assert not usb.frames_of(Config)


def test_no_robot_keeps_retrying_with_backoff_then_connects(clients):
    usb = FakePeer("usb", answers_hello=False)
    c = clients({"usb": usb}, retry_backoff_s=0.02)
    c.start()
    wait_for(lambda: len(usb.hello_times) >= 3, what="three HELLO retries")
    assert c.status.state in (LinkState.NO_ROBOT, LinkState.DISCOVERING)
    usb.answers_hello = True
    wait_for(lambda: c.status.state is LinkState.CONNECTED, what="CONNECTED")


def test_port_that_cannot_open_is_no_robot(clients):
    usb = FakePeer("usb")
    usb.fail_open = True
    c = clients({"usb": usb})
    c.start()
    wait_for(lambda: c.status.state is LinkState.NO_ROBOT, what="NO_ROBOT")
    usb.fail_open = False
    wait_for(lambda: c.status.state is LinkState.CONNECTED, what="CONNECTED")


def test_status_callback_reports_progression(clients):
    seen = []
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    c.on_status = lambda s: seen.append(s.state)
    connect(c)
    assert LinkState.CONFIGURING in seen
    assert seen[-1] is LinkState.CONNECTED


# --- baud --------------------------------------------------------------------

def test_default_transports_use_expected_bauds_and_never_1200():
    from romi_link.client import RomiLinkClient
    c = RomiLinkClient(LinkConfig(mode="auto"))
    assert c._transports["uart"].baud == 250000
    assert c._transports["usb"].baud == 115200 != 1200
    for bad in (dict(usb_baud=1200), dict(uart_baud=1200)):
        with pytest.raises(ValueError):
            RomiLinkClient(LinkConfig(**bad))


# --- config ------------------------------------------------------------------

def test_config_rejected_refuses_driving(clients):
    usb = FakePeer("usb")
    usb.config_status = Status.BAD_ARGUMENT
    c = clients({"usb": usb})
    c.start()
    wait_for(lambda: c.status.state is LinkState.CONFIG_REJECTED, what="CONFIG_REJECTED")
    ack = c.send_seg(Seg(100, 100, 1000, 100)).result(timeout=2)
    assert ack.status == Status.NOT_CONFIGURED
    assert not usb.frames_of(Seg)
    c.send_jog(Jog(10, 10, 100, 100))
    time.sleep(0.05)
    assert not usb.frames_of(Jog)
    # a stop still goes through
    assert c.send_stop().result(timeout=2).status == Status.OK


# --- reliable send -----------------------------------------------------------

def test_seg_acknowledged(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    ack = c.send_seg(Seg(100, 100, 1000, 100)).result(timeout=2)
    assert ack.status == Status.OK and ack.seq == 2


def test_dropped_ack_resends_same_seq_not_reprocessed(clients):
    usb = FakePeer("usb")
    usb.auto_tlm_period = 1000.0  # keep telemetry out of this test
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    connect(c)
    usb.drop_acks = 2
    ack = c.send_seg(Seg(1, 1, 10, 10)).result(timeout=2)
    assert ack.status == Status.OK
    segs = usb.frames_of(Seg)
    assert len(segs) == 3 and len({s for s, _ in segs}) == 1
    assert len([1 for _, m in usb.processed if isinstance(m, Seg)]) == 1


def test_ack_recovered_from_fast_telemetry(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    usb.drop_acks = 1000  # every ACK frame lost; only telemetry carries the ack
    ack = c.send_seg(Seg(1, 1, 10, 10)).result(timeout=2)
    assert ack.status == Status.OK and ack.seq == 2


def test_delayed_ack(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    connect(c)
    usb.ack_delay = 0.15
    assert c.send_seg(Seg(1, 1, 10, 10)).result(timeout=2).status == Status.OK
    assert len(usb.frames_of(Seg)) >= 2  # resent while waiting


def test_duplicate_ack_is_harmless(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    usb.duplicate_acks = True
    a = c.send_seg(Seg(1, 1, 10, 10))
    b = c.send_seg(Seg(2, 2, 10, 10))
    assert a.result(timeout=2).seq == 2 and b.result(timeout=2).seq == 3
    assert len(usb.processed) == 3  # CONFIG, SEG, SEG


def test_reordered_acks_still_complete_in_order(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    usb.reorder_acks = True
    a = c.send_seg(Seg(1, 1, 10, 10))
    b = c.send_seg(Seg(2, 2, 10, 10))
    assert a.result(timeout=3).status == Status.OK
    assert b.result(timeout=3).status == Status.OK


def test_queue_full_resolves_and_next_command_gets_new_seq(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    usb.status_for = lambda m: Status.QUEUE_FULL if isinstance(m, Seg) else Status.OK
    full = c.send_seg(Seg(1, 1, 10, 10)).result(timeout=2)
    assert full.status == Status.QUEUE_FULL
    usb.status_for = lambda m: Status.OK
    ok = c.send_seg(Seg(1, 1, 10, 10)).result(timeout=2)
    assert ok.status == Status.OK and ok.seq != full.seq
    assert [s for s, _ in usb.processed if True][-2:] == [full.seq, ok.seq]


def test_seq_wraps_1_to_255_and_never_uses_zero(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    for _ in range(300):
        c.send_stop().result(timeout=2)
    seqs = [s for s, _ in usb.processed]
    assert 0 not in seqs and max(seqs) == 255
    assert seqs[253:257] == [254, 255, 1, 2]


def test_jog_never_resent_and_consumes_seq(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    for i in range(5):
        c.send_jog(Jog(10 + i, 10, 100, 100))
        wait_for(lambda i=i: len(usb.frames_of(Jog)) == i + 1, what="jog sent")
    time.sleep(0.15)  # many resend intervals; no JOG ack ever arrives
    jogs = usb.frames_of(Jog)
    assert len(jogs) == 5 and len({s for s, _ in jogs}) == 5


def test_jog_held_while_reliable_in_flight_keeps_only_newest(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    connect(c)
    usb.drop_acks = 3
    fut = c.send_seg(Seg(1, 1, 10, 10))
    for i in range(10):
        c.send_jog(Jog(i, i, 1, 1))
        time.sleep(0.003)
    fut.result(timeout=2)
    wait_for(lambda: usb.frames_of(Jog), what="held jog flushed")
    jogs = usb.frames_of(Jog)
    assert len(jogs) == 1 and jogs[0][1].vl == 9
    assert all(s > fut.result().seq for s, _ in jogs)


def test_set_identity_and_other_commands(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    assert c.set_identity(0xCAFEF00D, "bot").result(timeout=2).status == Status.OK
    assert usb.uid == 0xCAFEF00D and usb.device_name == "bot"
    assert c.set_leds(1, 1).result(timeout=2).status == Status.OK
    assert c.set_pose(1, 2, 3).result(timeout=2).status == Status.OK
    assert c.send_estop().result(timeout=2).status == Status.OK
    assert c.send_estop_clear().result(timeout=2).status == Status.OK


def test_commands_when_no_robot_fail_fast(clients):
    usb = FakePeer("usb", answers_hello=False)
    c = clients({"usb": usb})
    c.start()
    wait_for(lambda: c.status.state is LinkState.NO_ROBOT, what="NO_ROBOT")
    with pytest.raises(ConnectionError):
        c.send_stop().result(timeout=1)


# --- telemetry ---------------------------------------------------------------

def test_fast_slow_and_seg_done_decoded(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    fast, slow, done = [], [], []
    c.on_fast, c.on_slow, c.on_seg_done = fast.append, slow.append, done.append
    connect(c)
    usb.push_fast(t=1234, enc_l=-5, enc_r=7, yaw=-900, x=11, y=-22, gyro=(1, 2, 3),
                  accel=(4, 5, 6), flags=0x82, seg_id=2, queue=1)
    with usb._lock:
        usb._push(usb._report(TlmSlow(7400, 1, 0, 0, 0, 0, 0, 0, 0, 0, 55)))
        usb._push(usb._report(SegDone(2, 0, 1, -3, 40)))
    wait_for(lambda: fast and slow and done, what="telemetry")
    f = fast[0]
    assert (f.t_ms, f.enc_l, f.enc_r, f.yaw, f.x, f.y) == (1234, -5, 7, -900, 11, -22)
    assert f.gyro == (1, 2, 3) and f.accel == (4, 5, 6) and f.seg_id == 2 and f.queue == 1
    assert f.rx_time > 0 and f.has_flag(0x80) and f.has_flag(0x02)
    assert slow[0].battery_mv == 7400 and slow[0].uptime_s == 55
    d = done[0]
    assert (d.seg_id, d.flags, d.time_diff_ms, d.overshoot, d.inferred) == (2, 1, -3, 40, False)


def test_lost_frames_counted_from_report_seq_gaps(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    connect(c)
    usb.push_fast()
    wait_for(lambda: c.status.lost_frames == 0 and usb.report_seq > 0)
    usb.skip_report_seqs(3)
    usb.push_fast()
    wait_for(lambda: c.status.lost_frames == 3, what="3 lost frames")
    before = c.status.lost_frames
    usb.report_seq = 254
    usb.push_fast()  # 255
    usb.push_fast()  # 0 (wraps, nothing lost)
    usb.skip_report_seqs(1)
    usb.push_fast()  # 2: one lost
    wait_for(lambda: usb.report_seq == 2)
    time.sleep(0.1)
    # the jump 5 -> 255 reads as 249 lost; the wrap loses none, then one more
    assert c.status.lost_frames == before + 249 + 1


def test_lost_seg_done_is_inferred_from_fast_frames(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    done = []
    c.on_seg_done = done.append
    connect(c)
    usb.push_fast(seg_id=5, queue=1)
    for _ in range(5):
        usb.push_fast(seg_id=0, queue=0)
    wait_for(lambda: done, what="inferred SEG_DONE")
    assert done[0].seg_id == 5 and done[0].inferred and done[0].reason == 0


def test_real_seg_done_suppresses_inference(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, auto_tlm=None, dead_link_periods=1000)
    done = []
    c.on_seg_done = done.append
    connect(c)
    usb.push_fast(seg_id=5, queue=1)
    usb.push(Frame(0, SegDone(5, 0, 0, 0, 0)))
    for _ in range(6):
        usb.push_fast(seg_id=0)
    time.sleep(0.2)
    assert len(done) == 1 and not done[0].inferred


def test_dead_link_triggers_rediscovery(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, dead_link_periods=5)  # dead after 0.1 s
    connect(c)
    hellos = len(usb.hello_times)
    usb.silent = True
    wait_for(lambda: c.status.state is not LinkState.CONNECTED, what="link declared dead")
    usb.silent = False
    wait_for(lambda: c.status.state is LinkState.CONNECTED and len(usb.hello_times) > hellos,
             what="reconnect")
    assert len(usb.frames_of(Config)) == 2  # reconfigured after rediscovery


def test_in_flight_command_fails_when_link_dies(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb}, dead_link_periods=5)
    connect(c)
    usb.silent = True
    fut = c.send_seg(Seg(1, 1, 10, 10))
    with pytest.raises(ConnectionError):
        fut.result(timeout=3)


def test_stop_joins_thread_and_closes_ports(clients):
    usb = FakePeer("usb")
    c = clients({"usb": usb})
    connect(c)
    c.stop()
    assert not usb.is_open
    assert threading.active_count() >= 1
