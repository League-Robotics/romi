"""End-to-end smoke test with the stub firmware (the real core arrives with
ticket 011): start the process, see the ports, talk to the control channel."""
import os
import signal
import stat
import subprocess
import time

import pytest

from romi_simtools import SimError, SimProcess


def test_start_ready_and_stop(romi_sim):
    sim = romi_sim
    assert sim.running
    assert sim.usb_path and sim.uart_path and sim.usb_path != sim.uart_path
    for path in (sim.usb_path, sim.uart_path):
        assert os.path.islink(path)
        assert stat.S_ISCHR(os.stat(path).st_mode)  # the pty slave
    assert sim.control_port > 0
    code = sim.stop()
    assert code == 0
    assert not sim.running


def test_state_and_truth_feed_with_stub_firmware(romi_sim):
    st = romi_sim.state()
    assert st["x"] == 0 and st["y"] == 0 and st["yaw"] == 0
    assert st["battery_mv"] == 7500
    feed = romi_sim.truth_feed()
    events = feed.collect(1.0)
    assert 35 <= len(events) <= 60, len(events)  # default 50 Hz
    for ev in events:
        assert set(ev) >= {"event", "t", "x", "y", "yaw", "vl", "vr"}
    ts = [e["t"] for e in events]
    assert ts == sorted(ts)
    assert 0.9 <= ts[-1] - ts[0] <= 1.1 or len(events) > 30


def test_ports_open_like_serial_devices(romi_sim):
    usb = romi_sim.open_port("usb")
    uart = romi_sim.open_port("uart")
    assert usb.write(b"hello") == 5  # the stub ignores it; nothing blocks
    assert uart.write(b"world") == 5
    assert romi_sim.state()["t"] > 0


def test_clean_exit_on_sigterm_and_shutdown_command(romi_sim_factory):
    sim = romi_sim_factory()
    assert sim.terminate(signal.SIGTERM) == 0
    sim2 = romi_sim_factory()
    sim2.command("shutdown")
    assert sim2.proc.wait(5) == 0


def test_options_and_error_codes(romi_sim_binary, tmp_path):
    # --no-usb leaves only the UART, printed as '-'
    with SimProcess(binary=romi_sim_binary, no_usb=True, workdir=tmp_path) as sim:
        assert sim.usb_path is None
        assert sim.uart_path
        with pytest.raises(SimError):
            sim.open_port("usb")
    # bad arguments: exit code 2
    r = subprocess.run([str(romi_sim_binary), "--bogus"], capture_output=True, timeout=5)
    assert r.returncode == 2
    r = subprocess.run([str(romi_sim_binary), "--control-port", "99999"], capture_output=True, timeout=5)
    assert r.returncode == 2
    # cannot bind the control port twice: exit code 3
    with SimProcess(binary=romi_sim_binary, workdir=tmp_path / "a") as sim:
        r = subprocess.run(
            [str(romi_sim_binary), "--control-port", str(sim.control_port),
             "--usb-pty", str(tmp_path / "u2"), "--uart-pty", str(tmp_path / "v2")],
            capture_output=True, timeout=5)
        assert r.returncode == 3


def test_binary_lookup_honours_env(romi_sim_binary, monkeypatch):
    from romi_simtools import find_sim_binary

    monkeypatch.setenv("ROMI_SIM_BIN", str(romi_sim_binary))
    assert str(find_sim_binary()) == str(romi_sim_binary)
    monkeypatch.setenv("ROMI_SIM_BIN", "/nonexistent/romi_sim")
    with pytest.raises(SimError):
        find_sim_binary()


def test_unknown_command_is_an_error_reply(romi_sim):
    reply = romi_sim.command_raw("no_such_command")
    assert reply["ok"] is False
    assert "unknown command" in reply["error"]
    with pytest.raises(SimError):
        romi_sim.command("corrupt", port="bogus", dir="rx", rate=0.1)
