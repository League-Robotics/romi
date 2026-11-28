"""Claim arbitration against the simulated robot (spec 10): a second client is
refused while the lease is held; the lease lapses when its owner dies; the robot
stops when its owner dies mid-motion; a new claim works afterwards."""
import os
import signal
import sys
import time

import pytest
from romi_interfaces.action import Move
from romi_interfaces.srv import Release

from rig import DONE, REJECTED, move_goal, wait_for

HERE = os.path.dirname(__file__)


def spawn_owner(r, owner, lease, distance=0.0):
    args = [sys.executable, "-u", os.path.join(HERE, "owner_proc.py"), owner, str(lease)]
    if distance:
        args.append(str(distance))
    import subprocess
    p = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                         stdin=subprocess.DEVNULL, start_new_session=True)
    r._extra_procs.append(p)
    lines = []
    token = []

    def read():
        for line in p.stdout:
            lines.append(line.strip())
    import threading
    threading.Thread(target=read, daemon=True).start()
    p.lines = lines
    wait_for(lambda: any(ln.startswith("TOKEN") for ln in lines), 30,
             f"owner process to claim ({lines})")
    p.token = [ln for ln in lines if ln.startswith("TOKEN")][0].split()[1]
    return p


def kill(p):
    os.killpg(p.pid, signal.SIGKILL)
    p.wait(5)


def test_second_client_refused_while_held(robot):
    tok = robot.keep_claim("alice", lease=3.0)
    other = robot.claim("bob", 5.0)
    assert not other.granted
    assert other.holder == "alice"
    wait_for(lambda: robot.status.last.claimed and robot.status.last.claim_owner == "alice", 5,
             "status shows the claim")
    # bob cannot drive with a made-up token nor release alice's lease
    gh, _ = robot.goal(Move, "/romi/move", move_goal("bob-token", distance=0.1))
    assert robot.result(gh, 5)[1].reason == REJECTED
    rel = robot.call(Release, "/romi/release", Release.Request(token="bob-token"))
    assert not rel.success
    assert robot.status.last.claimed
    # alice still drives
    gh, _ = robot.goal(Move, "/romi/move", move_goal(tok, distance=0.1, cruise=0.2))
    assert robot.result(gh, 20)[1].reason == DONE


def test_release_frees_the_robot(robot):
    tok = robot.keep_claim("alice", lease=3.0)
    for ev in robot._renewers:
        ev.set()
    rel = robot.call(Release, "/romi/release", Release.Request(token=tok))
    assert rel.success
    wait_for(lambda: not robot.status.last.claimed, 5, "status shows no claim")
    c = robot.claim("bob", 3.0)
    assert c.granted and c.holder == "bob"


def test_lease_lapses_when_the_owner_dies(robot):
    owner = spawn_owner(robot, "carol", 2.0)
    wait_for(lambda: robot.status.last.claimed and robot.status.last.claim_owner == "carol", 5,
             "carol's claim in status")
    assert not robot.claim("dave", 3.0).granted          # held while carol renews
    time.sleep(2.5)                                       # longer than the lease: she renews
    assert robot.status.last.claimed and robot.status.last.claim_owner == "carol"
    kill(owner)
    t0 = time.monotonic()
    # lease 2 s: lapses within ~2 s of her last renewal (+ the 2 Hz status heartbeat).
    wait_for(lambda: not robot.status.last.claimed, 6, "lease to lapse")
    assert time.monotonic() - t0 < 5.0
    c = robot.claim("dave", 3.0)
    assert c.granted and c.holder == "dave"


def test_robot_stops_when_the_owner_dies_mid_motion(robot):
    owner = spawn_owner(robot, "erin", 2.0, distance=3.0)
    wait_for(lambda: robot.truth()["vl"] > 0.1, 20, "robot moving under erin")
    kill(owner)
    t0 = time.monotonic()
    wait_for(lambda: not robot.status.last.claimed, 6, "lease to lapse")
    end = robot.settle(timeout=10)
    # lease lapse (<= ~2 s) + ramp down: far short of the 3 m asked for.
    assert time.monotonic() - t0 < 9
    assert 0.1 < end["x"] < 1.5, end
    assert abs(end["vl"]) < 0.01 and abs(end["vr"]) < 0.01
    # and a new owner can claim and drive
    tok = robot.keep_claim("frank", 3.0)
    before = robot.truth()["x"]
    gh, _ = robot.goal(Move, "/romi/move", move_goal(tok, distance=0.1, cruise=0.2))
    assert robot.result(gh, 20)[1].reason == DONE
    assert robot.settle()["x"] - before == pytest.approx(0.1, abs=0.02)
