"""Use cases whose entry point lives inside the robot container (next to romi_base
and the simulator): UC-009 (an autonomous program on the robot), UC-018 (finding the
32U4 on either serial port) and UC-020 (provisioning the identity)."""
import json

import pytest

import stackenv
from stackenv import compose_exec, rel


def last_json(text: str) -> dict:
    lines = [ln for ln in text.splitlines() if ln.startswith("{")]
    assert lines, text
    return json.loads(lines[-1])


def test_uc009_autonomous_program_on_the_robot(sim):
    a = sim.state()
    p = compose_exec("robot", "python3", "/work/tests/e2e/programs/autonomous.py", timeout=180)
    assert p.returncode == 0, p.stdout + p.stderr
    assert last_json(p.stdout)["reasons"] == [0, 0]
    fwd, lat, yaw = rel(a, sim.settle())
    assert fwd == pytest.approx(0.3, abs=0.03) and abs(lat) < 0.03
    assert yaw == pytest.approx(1.5708, abs=0.07)


@pytest.mark.parametrize("only", ["usb", "uart", "both"])
def test_uc018_the_link_is_found_on_either_port(stack_up, only):
    """A private simulated 32U4 with only that port (or both) and a private romi_base
    in link_mode auto (own ROS domain): it must find the robot and say which port."""
    p = compose_exec("robot", "python3", "/work/tests/e2e/programs/discovery.py", "--only", only, timeout=180)
    out = last_json(p.stdout)
    assert p.returncode == 0 and out["link"] == 3, out
    assert out["port"] == (only if only != "both" else out["port"]) and out["port"] in ("usb", "uart")


def test_uc020_provisioning_writes_identity_that_survives_a_power_cycle(stack_up):
    """The real `romi-provision` tool against a private simulated 32U4, then a power
    cycle on the same EEPROM file, then romi_base reports the new identity."""
    eeprom = "/tmp/e2e_prov_eeprom.bin"
    compose_exec("robot", "rm", "-f", eeprom)
    p = compose_exec("robot", "python3", "/work/tests/e2e/programs/provision_flow.py",
                     "e2e-bot", "1a2b3c4d", eeprom, timeout=180)
    out = last_json(p.stdout)
    assert out["exit"] == 0 and "identity confirmed" in out["output"], out
    assert out["persisted"] == {"name": "e2e-bot", "serial": "1A2B3C4D"}
    p = compose_exec("robot", "python3", "/work/tests/e2e/programs/discovery.py", "--only", "usb",
                     "--eeprom", eeprom, timeout=180)
    seen = last_json(p.stdout)
    assert seen["device_name"] == "e2e-bot" and seen["device_uid"].lower() == "1a2b3c4d", seen
