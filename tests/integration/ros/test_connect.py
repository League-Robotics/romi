"""Connecting: every link mode finds the simulated robot; the launch file works;
the node waits for a robot that appears later."""
import time

import pytest
from romi_interfaces.msg import RomiStatus

from rig import wait_for


@pytest.mark.parametrize("mode", ["usb", "uart", "auto"])
def test_link_modes_connect(make_rig, mode):
    r = make_rig(link_mode=mode)
    s = r.status.last
    assert s.link == RomiStatus.LINK_CONNECTED
    assert s.device_name == "romi"
    assert s.port == (mode if mode != "auto" else s.port)
    assert s.port in ("usb", "uart")
    assert not s.estop and not s.claimed
    # the node tells the robot's CONFIG: the 32U4 reports itself configured
    assert s.flags & 0x80


def test_uart_only_robot_auto_mode(make_rig):
    """auto finds the robot when only the UART exists."""
    r = make_rig(link_mode="auto", sim_options={"no_usb": True})
    assert r.status.last.port == "uart"


def test_usb_only_robot_auto_mode(make_rig):
    r = make_rig(link_mode="auto", sim_options={"no_uart": True})
    assert r.status.last.port == "usb"


def test_launch_file(make_rig):
    r = make_rig(link_mode="usb", use_launch=True)
    assert r.status.last.link == RomiStatus.LINK_CONNECTED and r.status.last.port == "usb"


def test_robot_appearing_after_the_node(make_rig):
    """The node starts while nothing answers on the pty, says so, and connects
    by itself once the robot is there."""
    r = make_rig(start_node=False)
    r.sim.inject_link_close("usb")
    r.start_node()
    wait_for(lambda: r.status.last is not None, 20, "first status")
    time.sleep(1.5)
    assert r.status.last.link != RomiStatus.LINK_CONNECTED
    r.sim.inject_link_open("usb")
    r.wait_connected(timeout=40)
