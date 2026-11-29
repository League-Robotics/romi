"""Host-side helpers of the end-to-end tests that need Docker itself: the stack's
names and ports (from the environment scripts/tests.d/70-e2e.sh or sim-up.sh used),
`docker compose exec` into a service, throw-away containers on the stack's network,
and a stdlib client for the simulator's control channel (ground truth) on its
published host port."""
from __future__ import annotations

import json
import math
import os
import socket
import subprocess
import time
from pathlib import Path
from typing import Any, Callable, Dict, List

ROOT = Path(__file__).resolve().parents[3]
PROJECT = os.environ.get("COMPOSE_PROJECT_NAME", "romi-sim")
NETWORK = f"{PROJECT}_romi"
SIM_PORT = int(os.environ.get("ROMI_SIM_PORT", "37777"))
WEB_PORT = int(os.environ.get("ROMI_WEB_PORT", "38080"))
ROBOTPY_IMAGE = os.environ.get("ROMI_ROBOTPY_IMAGE", "romi-robotpy")
BROWSER_IMAGE = os.environ.get("ROMI_BROWSER_IMAGE", "romi-e2e-browser")
COMPOSE = ["docker", "compose", "-f", str(ROOT / "compose" / "docker-compose.yml"),
           "--profile", "test", "--profile", "wpilib"]


def wait_for(cond: Callable[[], Any], timeout: float, what: str, period: float = 0.2):
    end = time.monotonic() + timeout
    while True:
        v = cond()
        if v:
            return v
        if time.monotonic() > end:
            raise AssertionError(f"timed out after {timeout:.0f}s waiting for {what}")
        time.sleep(period)


def compose_exec(service: str, *cmd: str, timeout: float = 180.0, check: bool = False):
    """Run a command in a compose service container (ROS environment sourced)."""
    p = subprocess.run(COMPOSE + ["exec", "-T", service, "/work/compose/ros-entry.sh", *cmd],
                       capture_output=True, text=True, timeout=timeout, cwd=ROOT)
    if check and p.returncode != 0:
        raise AssertionError(f"{service}: {cmd} failed ({p.returncode}):\n{p.stdout}\n{p.stderr}")
    return p


def service_container(service: str) -> str:
    cid = subprocess.run(COMPOSE + ["ps", "-q", service], capture_output=True, text=True,
                         cwd=ROOT).stdout.strip()
    assert cid, f"service {service} is not running"
    return cid


def service_ip(service: str) -> str:
    out = subprocess.run(["docker", "inspect", "-f",
                          "{{(index .NetworkSettings.Networks \"%s\").IPAddress}}" % NETWORK,
                          service_container(service)], capture_output=True, text=True).stdout.strip()
    assert out, f"no IP address for {service}"
    return out


class Sim:
    """The simulator's control channel on its published host port."""

    def __init__(self) -> None:
        self.s = socket.create_connection(("127.0.0.1", SIM_PORT), timeout=5)
        self.f = self.s.makefile("rwb")
        self.i = 0

    def command(self, cmd: str, **kw: Any) -> Dict[str, Any]:
        self.i += 1
        self.f.write(json.dumps({"id": self.i, "cmd": cmd, **kw}).encode() + b"\n")
        self.f.flush()
        while True:
            m = json.loads(self.f.readline())
            if m.get("id") == self.i:
                assert m.get("ok"), m
                return m

    def state(self) -> Dict[str, Any]:
        return self.command("state")["state"]

    def at_rest(self, eps: float = 0.003) -> bool:
        s = self.state()
        return abs(s["vl"]) < eps and abs(s["vr"]) < eps

    def settle(self, timeout: float = 25.0) -> Dict[str, Any]:
        wait_for(self.at_rest, timeout, "wheels at rest")
        time.sleep(0.5)
        wait_for(self.at_rest, timeout, "wheels at rest after the swing-back")
        return self.state()

    def close(self) -> None:
        self.s.close()


def rel(a: Dict[str, Any], b: Dict[str, Any]) -> tuple:
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    yaw = math.atan2(math.sin(b["yaw"] - a["yaw"]), math.cos(b["yaw"] - a["yaw"]))
    return dx * c + dy * s, -dx * s + dy * c, yaw


def logs(container: str) -> str:
    return subprocess.run(["docker", "logs", container], capture_output=True, text=True).stdout


class Program:
    """The sample WPILib program (examples/wpilib_sample) in a throw-away container."""

    def __init__(self, name: str, local: bool, speed: float = 0.3):
        self.name = f"{PROJECT}-{name}"
        subprocess.run(["docker", "rm", "-f", self.name], capture_output=True)
        if local:
            # UC-012: the program runs "on the robot": it shares the network namespace of
            # the bridge's container and reaches it as 127.0.0.1.
            net, host = ["--network", f"container:{service_container('bridge')}"], "127.0.0.1"
        else:
            # UC-013: another machine on the network: reaches the bridge by IP address
            # (the HALSim client of RobotPy 2026.2.2 does not resolve host names).
            net, host = ["--network", NETWORK], service_ip("bridge")
        subprocess.run(["docker", "run", "-d", "--init", "--name", self.name, *net,
                        "-v", f"{ROOT}:/work", "-w", "/work/examples/wpilib_sample",
                        "-e", f"HALSIMWS_HOST={host}", "-e", "HALSIMWS_PORT=3300",
                        "-e", f"TELEOP_SPEED={speed}", ROBOTPY_IMAGE,
                        "robotpy", "sim", "--nogui", "--ws-client"],
                       check=True, capture_output=True, cwd=ROOT)

    def log(self) -> str:
        return logs(self.name)

    def kill(self) -> None:
        subprocess.run(["docker", "kill", self.name], capture_output=True)

    def remove(self) -> None:
        subprocess.run(["docker", "rm", "-f", self.name], capture_output=True)
