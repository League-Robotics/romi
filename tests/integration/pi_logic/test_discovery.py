"""Link discovery, configuration and identity provisioning against the real
firmware in ``romi_sim`` (SUC-002, SUC-009; UC-018, UC-019, UC-020).

The firmware announces the UID in upper-case hex; compared case-insensitively.
Sim parameters: default plant, seed 1, ports are ptys in a per-test temporary
directory. Tolerances: none numeric; everything here is "did it connect to the
right port", judged with generous wall-clock deadlines (15 s) because other
processes share the machine.
"""
import os
import threading
import time

import pytest

from romi_link.api import LinkConfig
from romi_link.client import probe_device
from romi_link.provision import main as provision_main
from romi_link.telemetry import FastFlag, LinkState
from romi_link.transport import SerialMessageTransport

from pi_logic_rig import SLOW, Rig


class FakeOtherDevice:
    """A serial device that is not a ROMI robot: answers HELLO with another
    role (the library's own example, a radio bridge) on a pty."""

    def __init__(self, announce=b"DEVICE:RADIOBRIDGE:radio:bridge-1:0badcafe\n"):
        self.master, self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        self.announce = announce
        self.hellos = 0
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        import select
        buf = b""
        while not self._stop.is_set():
            r, _, _ = select.select([self.master], [], [], 0.05)
            if not r:
                continue
            try:
                buf += os.read(self.master, 256)
            except OSError:
                return
            while b"HELLO" in buf:
                buf = buf.split(b"HELLO", 1)[1]
                self.hellos += 1
                os.write(self.master, self.announce)

    def close(self):
        self._stop.set()
        self._t.join(2)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass


@pytest.fixture
def other_device():
    dev = FakeOtherDevice()
    yield dev
    dev.close()


def test_usb_only(romi_sim_factory):
    sim = romi_sim_factory(no_uart=True)
    rig = Rig(sim, mode="auto", uart_port="/nonexistent/uart").start()
    try:
        rig.wait_connected()
        assert rig.link.status.port == "usb"
        assert rig.link.status.device.role == "ROMI"
    finally:
        rig.stop()


def test_uart_only(romi_sim_factory):
    sim = romi_sim_factory(no_usb=True)
    rig = Rig(sim, mode="auto", usb_port="/nonexistent/usb").start()
    try:
        rig.wait_connected()
        assert rig.link.status.port == "uart"
    finally:
        rig.stop()


def test_both_present_prefers_usb_and_config_is_accepted(rig):
    st = rig.link.status
    assert st.state is LinkState.CONNECTED and st.port == "usb"
    # CONFIG was accepted (the firmware says so in its flags) and acked OK.
    rig.wait_for(lambda: rig.latest.flags & FastFlag.CONFIGURED, what="CONFIGURED flag")
    assert LinkState.CONFIGURING in [s.state for s in rig.statuses]
    assert rig.statuses[-1].state is LinkState.CONNECTED


def test_forced_uart_mode_ignores_usb(romi_sim):
    rig = Rig(romi_sim, mode="uart").start()
    try:
        rig.wait_connected()
        assert rig.link.status.port == "uart"
    finally:
        rig.stop()


def test_neither_present_retries_until_a_robot_appears(romi_sim):
    sim = romi_sim
    sim.inject_link_close("usb")
    sim.inject_link_close("uart")
    rig = Rig(sim, mode="auto", retry_backoff_s=0.2, hello_timeout_s=0.3).start()
    try:
        rig.wait_for(lambda: rig.link.status.state is LinkState.NO_ROBOT, what="NO_ROBOT")
        # It keeps cycling DISCOVERING / NO_ROBOT rather than giving up.
        rig.wait_for(lambda: sum(1 for s in rig.statuses
                                 if s.state is LinkState.DISCOVERING) >= 3,
                     what="repeated discovery attempts")
        assert rig.link.status.state is not LinkState.CONNECTED
        sim.faults_clear()   # re-opens the closed links
        rig.wait_connected()
    finally:
        rig.stop()


def test_nonexistent_devices_do_not_crash_the_client(romi_sim):
    rig = Rig(romi_sim, mode="auto", usb_port="/nonexistent/usb",
              uart_port="/nonexistent/uart", retry_backoff_s=0.1).start()
    try:
        rig.wait_for(lambda: sum(1 for s in rig.statuses
                                 if s.state is LinkState.NO_ROBOT) >= 1, what="NO_ROBOT")
        time.sleep(0.5)
        assert rig.link.status.state in (LinkState.NO_ROBOT, LinkState.DISCOVERING)
        assert rig.link._thread.is_alive()
    finally:
        rig.stop()


def test_non_romi_responder_is_ignored_on_usb(romi_sim_factory, other_device):
    sim = romi_sim_factory(no_usb=True)
    rig = Rig(sim, mode="auto", usb_port=other_device.path).start()
    try:
        rig.wait_connected()
        assert rig.link.status.port == "uart"          # the ROMI one, not the radio
        assert rig.link.status.device.role == "ROMI"
        assert other_device.hellos >= 1                # it was asked, and ignored
    finally:
        rig.stop()


def test_only_a_non_romi_device_means_no_robot(romi_sim_factory, other_device):
    sim = romi_sim_factory(no_usb=True, no_uart=True)
    rig = Rig(sim, mode="usb", usb_port=other_device.path, retry_backoff_s=0.2,
              hello_timeout_s=0.3).start()
    try:
        rig.wait_for(lambda: other_device.hellos >= 2, what="repeated probing")
        assert rig.link.status.state is not LinkState.CONNECTED
    finally:
        rig.stop()


# -- identity provisioning (SUC-009) ------------------------------------------------

def _probe(sim, which="usb"):
    tr = SerialMessageTransport(which, sim.port_path(which), 115200)
    tr.open()
    try:
        return probe_device(tr, SLOW)
    finally:
        tr.close()


def test_provisioning_changes_the_announced_identity_and_persists(romi_sim):
    sim = romi_sim
    before = _probe(sim)
    assert before.role == "ROMI"
    assert (before.name, before.serial.lower()) != ("robot-7", "1a2b3c4d")

    rc = provision_main(["--port", sim.port_path("usb"), "--name", "robot-7",
                         "--uid", "1a2b3c4d", "--timeout", "10"])
    assert rc == 0
    after = _probe(sim)
    assert (after.name, after.serial.lower()) == ("robot-7", "1a2b3c4d")
    assert _probe(sim, "uart").name == "robot-7"      # same identity on both ports

    # A power cycle (restart of the process on the same EEPROM file).
    sim.stop()
    sim.start()
    again = _probe(sim)
    assert (again.name, again.serial.lower()) == ("robot-7", "1a2b3c4d")

    # And the link client reports it as the connected device.
    rig = Rig(sim).start()
    try:
        rig.wait_connected()
        dev = rig.link.status.device
        assert (dev.name, dev.serial.lower()) == ("robot-7", "1a2b3c4d")
    finally:
        rig.stop()


def test_provisioning_over_the_uart(romi_sim):
    # 115200 instead of the real 250000: see pi_logic_rig (macOS pty limitation).
    uart = SerialMessageTransport("uart", romi_sim.port_path("uart"), 115200)
    rc = provision_main(["--port", romi_sim.port_path("uart"), "--link", "uart",
                         "--name", "uartbot", "--uid", "00c0ffee", "--timeout", "10"],
                        transports={"uart": uart})
    assert rc == 0
    dev = _probe(romi_sim, "uart")
    assert (dev.name, dev.serial.lower()) == ("uartbot", "00c0ffee")


def test_provisioning_fails_cleanly_with_no_robot(romi_sim_factory):
    sim = romi_sim_factory(no_uart=True)
    sim.inject_link_close("usb")
    rc = provision_main(["--port", sim.usb_path, "--name", "x", "--timeout", "1.5"])
    assert rc != 0
