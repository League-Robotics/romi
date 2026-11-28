"""Assertions over the recorded events of the container proof (proof.sh).

usage: check_proof.py EVENTS.jsonl ROBOT1.log ROBOT2.log

EVENTS.jsonl is written by fake_romi_base.py (what the bridge did to romi_base)
with ``mark`` lines appended by proof.sh between the phases; the order of lines
is the order of events.
"""
import json
import re
import sys

events = [json.loads(line) for line in open(sys.argv[1]) if line.strip()]
fails = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        fails.append(msg)


def between(a, b):
    ia = next(i for i, e in enumerate(events) if e["ev"] == "mark" and e["name"] == a)
    ib = next((i for i, e in enumerate(events) if e["ev"] == "mark" and e["name"] == b), len(events))
    return events[ia + 1:ib]


def drive(evs):
    return [e for e in evs if e["ev"] == "wheel_cmd" and e["accepted"] and e["expiry_ms"] > 1]


def stops(evs):
    return [e for e in evs if e["ev"] == "stop"]


# phase 0: another driver holds the robot, the bridge is refused and reports disabled
p0 = between("robot1_started", "other_released")
check(any(e["ev"] == "claim" and not e["granted"] and e["owner"] == "wpilib" for e in p0),
      "claim refused while another driver holds the robot")
check(not drive(p0), "no motor command reaches wheel_cmd while refused")
r = open(sys.argv[2]).read()
check("ENABLED=0" in r, "program reported disabled while refused")

# phase 1: claim granted, enabled, motor output reaches wheel_cmd
p1 = between("other_released", "disable")
d1 = drive(p1)
check(any(e["ev"] == "claim" and e["granted"] and e["owner"] == "wpilib" for e in p1), "claim granted to wpilib")
check(len(d1) >= 10, "wheel_cmd resent at a fixed rate (%d commands)" % len(d1))
check(all(abs(e["left"] - 0.25) < 1e-3 and abs(e["right"] - 0.25) < 1e-3 and e["expiry_ms"] == 150 for e in d1),
      "motor output 0.5 -> 0.25 m/s on both wheels (right inversion undone), expiry 150 ms")
check(sum(1 for e in p1 if e["ev"] == "claim" and e["granted"] and e["renew"]) >= 1, "lease renewed")
check(any(e["ev"] == "leds" for e in p1), "LED outputs reached /romi/leds")

# encoders flowed back to the program
counts = [tuple(map(int, m)) for m in re.findall(r"STATE enc=(-?\d+),(-?\d+)", r)]
check(counts and max(c[0] for c in counts) > 100 and max(c[1] for c in counts) > 100,
      "encoder counts came back to the program: %s" % counts[-3:])
check("ENABLED=1" in r, "program saw itself enabled")

# phase 2: disable through the operator service, then enable again
p2 = between("disable", "enable")
check(len(stops(p2)) >= 1, "stop on disable")
check(not drive(p2[[i for i, e in enumerate(p2) if e["ev"] == "stop"][0]:]), "no motion while disabled")
p3 = between("enable", "kill1")
check(len(drive(p3)) >= 5, "motion resumes after re-enable")

# phase 3: process killed
p4 = between("kill1", "robot2_started")
check(len(stops(p4)) >= 1 and any(e["ev"] == "release" and e["ok"] for e in p4), "stop and release when the program is killed")
check(not drive(p4[[i for i, e in enumerate(p4) if e["ev"] == "stop"][0]:]), "no motion after the kill")

# phase 4: program silent (container frozen) -> heartbeat notices
p5 = between("pause", "end")
check(len(stops(p5)) >= 1, "stop when the program goes silent")
check(not drive(p5[[i for i, e in enumerate(p5) if e["ev"] == "stop"][0]:]), "no motion after silence")

sys.exit(1 if fails else 0)
