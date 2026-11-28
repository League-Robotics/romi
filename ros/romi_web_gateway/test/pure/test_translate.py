import json

import pytest

from romi_web_gateway import translate as tr


def test_parse_client_message():
    assert tr.parse_client_message('{"type":"stop"}') == {"type": "stop"}
    for bad in ("nope", "[]", '{"type":3}', "{}"):
        with pytest.raises(tr.BadMessage):
            tr.parse_client_message(bad)


def test_jog_to_drive():
    d = tr.jog_to_drive({"type": "jog", "vx": 0.2, "omega": -1, "expiry_ms": 200}, "tok")
    assert d == {"vx": 0.2, "omega": -1.0, "expiry_ms": 200, "claim_token": "tok"}


@pytest.mark.parametrize("msg", [
    {"vx": 0.1, "omega": 0, "expiry_ms": 10},
    {"vx": 0.1, "omega": 0, "expiry_ms": 5000},
    {"vx": 0.1, "omega": 0},
    {"vx": "x", "omega": 0, "expiry_ms": 100},
    {"vx": float("nan"), "omega": 0, "expiry_ms": 100},
    {"vx": True, "omega": 0, "expiry_ms": 100},
    {"omega": 0, "expiry_ms": 100},
])
def test_jog_rejects(msg):
    with pytest.raises(tr.BadMessage):
        tr.jog_to_drive(msg, "")


def test_jog_expiry_clamped_to_max():
    assert tr.jog_to_drive({"vx": 0, "omega": 0, "expiry_ms": 900}, "", 500)["expiry_ms"] == 500


def test_joy():
    assert tr.joy_to_msg({"axes": [2, -3, 0.5], "buttons": [1, 0, True, 7]}) == \
        {"axes": [1.0, -1.0, 0.5], "buttons": [1, 0, 1, 1]}
    with pytest.raises(tr.BadMessage):
        tr.joy_to_msg({"axes": "x", "buttons": []})
    with pytest.raises(tr.BadMessage):
        tr.joy_to_msg({"axes": ["a"], "buttons": []})


def test_watchdog_timeout():
    assert tr.watchdog_timeout_s(100) == 0.4
    assert tr.watchdog_timeout_s(500) == 1.0


def test_state_without_data():
    s = tr.build_state(None, None, None, False, 1.0)
    assert s["type"] == "state" and s["link"] == "no_robot" and s["estop"] is None
    assert s["battery_v"] is None and s["odom"]["x"] is None and s["driver"] is False
    json.dumps(s)


def test_state_with_data():
    st = {"link": 3, "device_name": "robot-1", "estop": False, "claimed": True, "claim_owner": "gateway"}
    odom = {"x": 0.1, "y": 0.0, "yaw": 0.01, "vx": 0.2, "omega": 0.0, "extra": 1}
    s = tr.build_state(st, odom, 7.31, True, 5.0)
    assert s["link"] == "connected" and s["device_name"] == "robot-1" and s["claimed"] is True
    assert s["claim_owner"] == "gateway" and s["driver"] is True and s["battery_v"] == 7.31
    assert s["odom"] == {"x": 0.1, "y": 0.0, "yaw": 0.01, "vx": 0.2, "omega": 0.0}


def test_bump_frame():
    assert tr.bump_frame({"kind": 1, "count": 3, "peak": -40}) == \
        {"type": "bump", "kind": "skid", "count": 3, "peak": -40}
    assert tr.bump_frame({"kind": 0, "count": 1, "peak": 9})["kind"] == "impact"


def test_move_goal_defaults_and_modes():
    g = tr.move_goal({"distance": 0.5}, "t")
    assert g["mode"] == 0 and g["distance"] == 0.5 and g["rotation"] == 0.0 and g["claim_token"] == "t"
    assert g["replace"] is False
    assert tr.move_goal({"mode": "wheels", "left_distance": 1, "right_distance": 1}, "")["mode"] == 1
    with pytest.raises(tr.BadMessage):
        tr.move_goal({"mode": "sideways"}, "")
    with pytest.raises(tr.BadMessage):
        tr.move_goal({"distance": "far"}, "")
    with pytest.raises(tr.BadMessage):
        tr.move_goal({"replace": 1}, "")


def test_go_to_goal():
    g = tr.go_to_goal({"frame": "world", "x": 1, "y": 2, "speed": 0.2}, "t")
    assert g["frame"] == 1 and g["x"] == 1.0 and g["arrive"] == 0.0
    assert tr.go_to_goal({"x": 1}, "")["frame"] == 0
    with pytest.raises(tr.BadMessage):
        tr.go_to_goal({"frame": "moon"}, "")


def test_results_use_lowercase_reason_names():
    for n, name in enumerate(["done", "stop", "timeout", "estop", "aborted", "rejected"]):
        assert tr.move_result({"reason": n})["reason"] == name
        assert tr.go_to_result({"reason": n})["reason"] == name
    assert tr.move_result({"reason": 0, "distance": 0.5, "rotation": 0.1}) == \
        {"reason": "done", "message": "", "distance": 0.5, "rotation": 0.1}


def test_claim_mapping():
    assert tr.claim_request({"owner": "me", "lease_s": 10}, 3) == {"owner": "me", "lease_s": 10.0, "token": ""}
    assert tr.claim_request({}, 3)["lease_s"] == 3.0
    r = tr.claim_response({"granted": True, "token": "x", "lease_expires": 5, "holder": "me"})
    assert r == {"granted": True, "token": "x", "lease_expires": 5.0, "holder": "me", "message": ""}


def test_yaw_from_quaternion():
    import math
    assert tr.yaw_from_quaternion(math.sin(0.5), math.cos(0.5)) == pytest.approx(1.0)
