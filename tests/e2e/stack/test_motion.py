"""Use cases UC-001 .. UC-008, UC-010, UC-019, UC-022, UC-023 end to end: a ROS 2
client in a SECOND container (the tester) drives the stack (romi_base + the real
firmware in romi_sim, in the robot container) through the public ROS interface
and every outcome is judged against the simulator's ground truth over TCP.

Tolerances (why): the firmware stops on its own odometry, the plant has motor lag
and a ramp, the wheels swing back a little after a stop, and the machine is shared
and loaded; so after ``settle()`` a straight distance is within 20 mm (about 7% of
0.3 m), headings within 0.07 rad (4 degrees), and speeds within a 40% band (the
ramp-up overshoots by ~25%: untuned gains, a known state).
"""
import math
import time

import pytest
from geometry_msgs.msg import Twist
from romi_interfaces.action import GoTo, Move
from romi_interfaces.msg import DriveCommand, RomiStatus, WheelCommand
from std_srvs.srv import Trigger

from e2e import (ABORTED, DONE, ESTOP, REJECTED, STATUS_ABORTED, STATUS_SUCCEEDED, STOP,
                 goto_goal, move_goal, wait_for, wrap_pi)

D_TOL = 0.020
YAW_TOL = 0.07


def rel(a, b):
    """(forward, lateral, yaw) of truth b in the frame of truth a."""
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    return dx * c + dy * s, -dx * s + dy * c, wrap_pi(b["yaw"] - a["yaw"])


def stream(robot, pub, make, seconds, hz=20.0):
    """Publish make() at hz until the robot reacts, then for `seconds` more;
    returns the truth samples (~10 Hz). (A fresh publisher can be matched late
    and early messages are lost, so the timing is tied to the robot's reaction.)"""
    samples = []
    end = time.monotonic() + 10.0
    while time.monotonic() < end:
        pub.publish(make())
        time.sleep(1.0 / hz)
        s = robot.truth()
        if abs(s["vl"]) + abs(s["vr"]) > 0.02:
            break
    end = time.monotonic() + seconds
    n = 0
    while time.monotonic() < end:
        pub.publish(make())
        n += 1
        if n % int(hz / 10) == 0:
            samples.append(robot.truth())
        time.sleep(1.0 / hz)
    return samples


def run_move(r, tok, **kw):
    gh, fb = r.goal(Move, "/romi/move", move_goal(tok, **kw))
    status, res = r.result(gh, 60)
    return status, res, fb


# --- UC-001 / UC-002: bounded-time velocity and wheel jogs ------------------

def test_uc001_body_velocity_for_a_bounded_time(robot, token):
    pub = robot.pub(DriveCommand, "/romi/drive")

    def make():
        m = DriveCommand()
        m.vx, m.omega, m.expiry_ms, m.claim_token = 0.2, 0.0, 300, token
        return m
    a = robot.truth()
    smp = stream(robot, pub, make, 1.2)
    assert max(x["vl"] for x in smp) == pytest.approx(0.2, rel=0.4)
    assert max(x["vr"] for x in smp) == pytest.approx(0.2, rel=0.4)
    end = robot.settle()                      # the stream stopped: the jog expires and the robot ramps to rest
    fwd, lat, yaw = rel(a, end)
    assert 0.15 < fwd < 0.45 and abs(lat) < 0.03 and abs(yaw) < YAW_TOL
    time.sleep(1.0)                           # bounded: nothing moves it any more
    assert abs(robot.truth()["x"] - end["x"]) < 0.005


def test_uc001_a_wrong_token_moves_nothing(robot, token):
    pub = robot.pub(DriveCommand, "/romi/drive")
    a = robot.truth()
    for _ in range(25):
        m = DriveCommand()
        m.vx, m.expiry_ms, m.claim_token = 0.2, 300, "not-the-token"
        pub.publish(m)
        time.sleep(0.05)
    time.sleep(0.5)
    assert abs(robot.truth()["x"] - a["x"]) < 0.005


def test_uc002_raw_wheel_speeds(robot, token):
    pub = robot.pub(WheelCommand, "/romi/wheel_cmd")

    def make():
        m = WheelCommand()
        m.left, m.right, m.expiry_ms, m.claim_token = 0.10, 0.20, 300, token
        return m
    a = robot.truth()
    smp = stream(robot, pub, make, 1.2)
    assert max(x["vl"] for x in smp) == pytest.approx(0.10, rel=0.4)
    assert max(x["vr"] for x in smp) == pytest.approx(0.20, rel=0.4)
    end = robot.settle()
    fwd, lat, yaw = rel(a, end)
    assert yaw > 0.1 and fwd > 0.1             # right wheel faster: an arc to the left


# --- UC-003 .. UC-006: moves ---------------------------------------------------

def test_uc003_relative_move_forward_then_turn(robot, token):
    a = robot.truth()
    status, res, fb = run_move(robot, token, distance=0.3, cruise=0.2)
    assert status == STATUS_SUCCEEDED and res.reason == DONE
    b = robot.settle()
    fwd, lat, yaw = rel(a, b)
    assert fwd == pytest.approx(0.3, abs=D_TOL) and abs(lat) < 0.01 and abs(yaw) < YAW_TOL
    assert res.distance == pytest.approx(0.3, abs=D_TOL)       # odometry agrees with the truth
    assert len(fb) >= 3                                        # feedback at ~10 Hz while it moves
    status, res, _ = run_move(robot, token, rotation=math.pi / 2, cruise=0.15)
    assert res.reason == DONE
    c = robot.settle()
    fwd, lat, yaw = rel(b, c)
    assert yaw == pytest.approx(math.pi / 2, abs=YAW_TOL) and math.hypot(fwd, lat) < 0.015


def test_uc004_chain_moves_into_one_path(robot, token):
    """Three goals sent without waiting (chain): forward, turn left 90, forward.
    (Known gap, tracked separately: the planner stops the robot between chained
    moves; the path is still right.)"""
    a = robot.truth()
    gs = [robot.goal(Move, "/romi/move", move_goal(token, distance=0.2, cruise=0.2)),
          robot.goal(Move, "/romi/move", move_goal(token, rotation=math.pi / 2, cruise=0.15)),
          robot.goal(Move, "/romi/move", move_goal(token, distance=0.2, cruise=0.2))]
    results = [robot.result(gh, 60) for gh, _ in gs]
    assert [r.reason for _, r in results] == [DONE, DONE, DONE]
    fwd, lat, yaw = rel(a, robot.settle())
    assert fwd == pytest.approx(0.2, abs=0.03) and lat == pytest.approx(0.2, abs=0.03)
    assert yaw == pytest.approx(math.pi / 2, abs=YAW_TOL)


def test_uc005_replace_the_current_motion(robot, token):
    a = robot.truth()
    gh1, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=1.5, cruise=0.2))
    wait_for(lambda: robot.truth()["vl"] > 0.1, 15, "the long move under way")
    gh2, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=0.2, cruise=0.2, replace=True))
    s1, r1 = robot.result(gh1, 30)
    s2, r2 = robot.result(gh2, 60)
    assert r1.reason == ABORTED and s1 == STATUS_ABORTED
    assert r2.reason == DONE and s2 == STATUS_SUCCEEDED
    fwd, lat, _ = rel(a, robot.settle())
    assert 0.2 < fwd < 1.0 and abs(lat) < 0.03          # it did not complete the 1.5 m


def test_uc006_go_to_a_point(robot, token):
    a = robot.truth()
    gh, fb = robot.goal(GoTo, "/romi/go_to",
                        goto_goal(token, frame=0, x=0.3, y=0.2, speed=0.2, arrive=0.02))
    status, res = robot.result(gh, 60)
    assert res.reason == DONE and status == STATUS_SUCCEEDED
    fwd, lat, _ = rel(a, robot.settle())
    assert math.hypot(fwd - 0.3, lat - 0.2) < 0.05       # arrive 2 cm, plus stop swing and odometry error
    assert len(fb) >= 1


# --- UC-007 / UC-008: stop and emergency stop -----------------------------------

def test_uc007_stop(robot, token):
    a = robot.truth()
    gh, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=1.5, cruise=0.2))
    wait_for(lambda: robot.truth()["vl"] > 0.1, 15, "moving")
    assert robot.call(Trigger, "/romi/stop", Trigger.Request()).success
    status, res = robot.result(gh, 15)
    assert res.reason == STOP
    fwd, _, _ = rel(a, robot.settle())
    assert 0.0 < fwd < 1.0


def test_uc008_estop_and_clear(robot, token):
    gh, _ = robot.goal(Move, "/romi/move", move_goal(token, distance=1.5, cruise=0.2))
    wait_for(lambda: robot.truth()["vl"] > 0.1, 15, "moving")
    assert robot.call(Trigger, "/romi/estop", Trigger.Request()).success
    status, res = robot.result(gh, 15)
    assert res.reason == ESTOP
    robot.settle()
    wait_for(lambda: robot.status.last.estop, 10, "status.estop latched")
    # Latched: a new goal is refused and nothing moves.
    a = robot.truth()
    status, res, _ = run_move(robot, token, distance=0.2, cruise=0.2)
    assert res.reason in (REJECTED, ESTOP)
    time.sleep(0.5)
    assert abs(robot.truth()["x"] - a["x"]) < 0.005
    assert robot.call(Trigger, "/romi/estop_clear", Trigger.Request()).success
    wait_for(lambda: not robot.status.last.estop, 10, "estop cleared")
    status, res, _ = run_move(robot, token, distance=0.1, cruise=0.2)
    assert res.reason == DONE


# --- UC-010: what a ROS client on another machine sees --------------------------

def test_uc010_topics_reach_a_client_in_another_container(robot, token):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, Imu, JointState
    odom, imu = robot.sub(Odometry, "/romi/odom"), robot.sub(Imu, "/romi/imu")
    joints, batt = robot.sub(JointState, "/romi/joint_states"), robot.sub(BatteryState, "/romi/battery")
    wait_for(lambda: odom.last and imu.last and joints.last and batt.last, 15, "all topics")
    o0 = odom.last.pose.pose.position           # odometry is cumulative since the 32U4 booted
    a = robot.truth()
    status, res, _ = run_move(robot, token, distance=0.3, cruise=0.2)
    assert res.reason == DONE
    end = robot.settle()
    wait_for(lambda: math.hypot(odom.last.pose.pose.position.x - o0.x,
                                odom.last.pose.pose.position.y - o0.y) > 0.25, 10, "odometry to arrive")
    o1 = odom.last.pose.pose.position
    assert math.hypot(o1.x - o0.x, o1.y - o0.y) == pytest.approx(rel(a, end)[0], abs=0.02)   # odometry vs truth
    assert batt.last.voltage == pytest.approx(7.5, abs=0.5)
    assert 9.0 < imu.last.linear_acceleration.z < 10.6          # at rest: about 1 g up
    assert set(joints.last.name) == {"left_wheel_joint", "right_wheel_joint"}


# --- UC-019: CONFIG at connect --------------------------------------------------

def test_uc019_config_is_sent_again_after_a_power_cycle(robot, token):
    """A power cycle of the 32U4 (sim `reset`) forgets its configuration; romi_base
    must reconnect and send CONFIG again. Judged by the telemetry flag and by a
    move of the right length (a robot configured wrongly would go the wrong way)."""
    robot.drop_claims()
    robot.sim.command("reset", eeprom=False)
    time.sleep(0.5)
    robot.wait_connected(timeout=90)
    tok = robot.keep_claim("e2e", lease=4.0)
    robot.settle()
    a = robot.truth()
    status, res, _ = run_move(robot, tok, distance=0.3, cruise=0.2)
    assert res.reason == DONE
    assert rel(a, robot.settle())[0] == pytest.approx(0.3, abs=D_TOL)


# --- UC-022: stop when commands stop --------------------------------------------

def test_uc022_the_robot_stops_when_the_commands_stop(robot):
    pub = robot.pub(Twist, "/romi/cmd_vel")

    def make():
        m = Twist()
        m.linear.x = 0.2
        return m
    stream(robot, pub, make, 1.0)
    t_last = time.monotonic()                  # the client stops publishing here (as if it died)
    wait_for(lambda: abs(robot.truth()["vl"]) < 0.01 and abs(robot.truth()["vr"]) < 0.01, 5, "wheels to stop")
    assert time.monotonic() - t_last < 2.0     # expiry 250 ms + ramp down + swing-back + polling latency
    x = robot.settle()["x"]
    time.sleep(1.0)
    assert abs(robot.truth()["x"] - x) < 0.005


# --- UC-023: competing drivers --------------------------------------------------

def test_uc023_competing_programs(robot):
    holder = robot.keep_claim("program-a", lease=4.0)
    refused = robot.claim("program-b", 4.0)
    assert not refused.granted and refused.holder == "program-a"
    # B's motion is refused: a goal with a foreign token, and a Twist.
    a = robot.truth()
    status, res, _ = run_move(robot, "wrong-token", distance=0.2, cruise=0.2)
    assert res.reason == REJECTED
    pub = robot.pub(Twist, "/romi/cmd_vel")
    for _ in range(15):
        m = Twist()
        m.linear.x = 0.2
        pub.publish(m)
        time.sleep(0.05)
    time.sleep(0.5)
    assert abs(robot.truth()["x"] - a["x"]) < 0.005
    # Stop and estop are accepted from anyone (safety).
    assert robot.call(Trigger, "/romi/stop", Trigger.Request()).success
    # A releases: B can have it.
    robot.drop_claims()
    granted = robot.claim("program-b", 4.0)
    assert granted.granted and granted.holder == "program-b"
    robot.release(granted.token)
    # A lapsing lease frees the robot too.
    first = robot.claim("program-a", 1.0)
    assert first.granted
    got = []

    def lapsed():
        r = robot.claim("program-b", 4.0)
        if r.granted:
            got.append(r.token)
        return r.granted
    wait_for(lapsed, 10, "lease of program-a to lapse")
    robot.release(got[0])
