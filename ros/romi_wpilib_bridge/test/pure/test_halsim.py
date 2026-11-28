"""Pure tests of the HALSim layer: no ROS, no RobotPy. The recorded file is the
output of examples/wpilib_sample/robot.py under RobotPy 2026.2.2 (see
docs/design/spec-addenda/wpilib-mapping.md)."""
import json
import math
import os

import pytest

from romi_wpilib_bridge.halsim import (
    ENCODER_PERIOD_STOPPED, BridgeConfig, BridgeCore, decode, encode)

DATA = os.path.join(os.path.dirname(__file__), "data", "recorded_robotpy_2026.2.2.jsonl")


def recorded():
    with open(DATA) as f:
        return [line.strip() for line in f if line.strip()]


def msgs(core):
    return [json.loads(t) for t in core.pending_messages()]


def feed(core, typ, dev, data):
    core.on_text(encode(typ, dev, data))


def program_with_robot(**cfg):
    """A core that has seen the recorded RobotPy startup, link and claim up."""
    core = BridgeCore(BridgeConfig(**cfg))
    core.on_connect()
    for line in recorded():
        core.on_text(line)
    core.set_link(True, False)
    core.set_claim(True)
    return core


def test_encode_decode_roundtrip_and_errors():
    m = decode(encode("PWM", "0", {"<speed": 0.5}))
    assert (m.type, m.device, m.data) == ("PWM", "0", {"<speed": 0.5})
    assert decode('{"type":"DriverStation","data":{">enabled":true}}').device == ""
    for bad in ("nope", "[]", '{"type":1,"data":{}}', '{"type":"x"}'):
        with pytest.raises(ValueError):
            decode(bad)


def test_recorded_messages_all_decode():
    lines = recorded()
    assert len(lines) > 50
    for line in lines:
        decode(line)


def test_motor_output_maps_to_fraction_of_max_wheel_speed():
    core = program_with_robot(max_wheel_speed=0.4)
    # The recording ends with the sample robot driving left=+0.5, right=-0.5
    # (right motor inverted by the program).
    assert core.wheel_speeds() == pytest.approx((0.2, 0.2))
    feed(core, "PWM", "0", {"<speed": 1.0})
    feed(core, "PWM", "1", {"<speed": -1.0})
    assert core.wheel_speeds() == pytest.approx((0.4, 0.4))
    feed(core, "PWM", "0", {"<speed": 7.0})  # out of range is clamped
    assert core.wheel_speeds()[0] == pytest.approx(0.4)


def test_right_motor_polarity_can_be_turned_off():
    core = program_with_robot(right_motor_inverted=False)
    assert core.wheel_speeds() == pytest.approx((0.25, -0.25))


def test_resend_policy_while_enabled_and_stop_on_disable():
    core = program_with_robot(resend_hz=20.0, expiry_factor=3.0)
    a = core.drive_tick(0.0)
    assert (a.kind, a.expiry_ms) == ("cmd", 150)
    assert core.drive_tick(0.01) is None  # rate limited
    b = core.drive_tick(0.05)
    assert b.kind == "cmd" and (b.left, b.right) == (a.left, a.right)
    core.set_claim(False)  # claim lost: disabled
    assert core.drive_tick(0.10).kind == "stop"
    assert core.drive_tick(0.15) is None  # a single stop, then silence
    assert core.drive_tick(0.20) is None


@pytest.mark.parametrize("breaker", ["claim", "link", "estop", "disconnect", "operator"])
def test_every_way_of_becoming_disabled_stops(breaker):
    core = program_with_robot()
    assert core.drive_tick(0.0).kind == "cmd"
    if breaker == "claim":
        core.set_claim(False)
    elif breaker == "link":
        core.set_link(False, False)
    elif breaker == "estop":
        core.set_link(True, True)
    elif breaker == "operator":
        core.operator_enable = False
    else:
        core.on_disconnect()
    assert core.drive_tick(0.05).kind == "stop"


def test_motor_output_does_not_survive_a_disable():
    core = program_with_robot()
    assert core.drive_tick(0.0).kind == "cmd"
    core.set_claim(False)
    assert core.drive_tick(0.05).kind == "stop"
    core.set_claim(True)
    a = core.drive_tick(0.1)
    assert (a.left, a.right) == (0.0, 0.0)  # program must write the motors again


def test_driver_station_reports_enabled_only_when_everything_is_ok():
    core = BridgeCore()
    core.on_connect()
    ds = msgs(core)[0]
    assert ds["type"] == "DriverStation" and ds["data"][">enabled"] is False
    assert msgs(core) == []  # nothing changed
    core.set_link(True, False)
    core.set_claim(False)  # refused by another driver
    assert msgs(core) == []
    core.set_claim(True)
    ds = msgs(core)[0]
    assert ds["data"][">enabled"] is True and ds["data"][">ds"] is True
    assert ds["data"][">new_data"] is True


def test_encoder_counts_are_relative_and_registered_by_channel():
    core = program_with_robot()
    core.set_encoders(0.0, 1000, -2000)
    assert [m for m in msgs(core) if m["type"] == "Encoder"] != []
    core.set_encoders(0.1, 1100, -2150)
    out = {m["device"]: m["data"] for m in msgs(core) if m["type"] == "Encoder"}
    # recorded: encoder device 0 on DIO 4/5 (left), 1 on DIO 6/7 (right)
    assert out["0"][">count"] == 100
    assert out["1"][">count"] == -150
    assert out["0"][">period"] == pytest.approx(0.1 / 100)


def test_encoder_period_is_max_when_stopped_and_counts_wrap():
    core = program_with_robot()
    core.set_encoders(0.0, 2**31 - 10, 0)
    core.set_encoders(0.1, -2**31 + 10, 0)  # wrapped: moved +20
    out = {m["device"]: m["data"] for m in msgs(core) if m["type"] == "Encoder"}
    assert out["0"][">count"] == 20
    assert out["1"][">period"] == ENCODER_PERIOD_STOPPED
    core.set_encoders(0.5, -2**31 + 10, 0)
    assert {m["device"]: m["data"] for m in msgs(core) if m["type"] == "Encoder"}["0"][">period"] == ENCODER_PERIOD_STOPPED


def test_encoder_reverse_direction_and_swapped_channels():
    core = BridgeCore()
    core.on_connect()
    feed(core, "Encoder", "0", {"<init": True, "<channel_a": 5, "<channel_b": 4})
    feed(core, "Encoder", "1", {"<init": True, "<channel_a": 6, "<channel_b": 7})
    feed(core, "Encoder", "1", {"<reverse_direction": True})
    feed(core, "Encoder", "2", {"<init": True, "<channel_a": 1, "<channel_b": 2})  # unsupported
    core.set_encoders(0.0, 0, 0)
    core.set_encoders(0.1, 50, 50)
    out = {m["device"]: m["data"] for m in msgs(core) if m["type"] == "Encoder"}
    assert out["0"][">count"] == -50 and out["1"][">count"] == -50 and "2" not in out


def test_gyro_and_accel_use_upstream_axis_conventions():
    core = program_with_robot()
    core.set_imu(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 9.80665))
    # yaw rate +90 deg/s counter-clockwise for one second
    for i in range(1, 11):  # ten 0.1 s samples
        core.set_imu(i / 10.0, (0.0, 0.0, math.pi / 2), (0.980665, 0.0, 9.80665))
    out = {m["type"]: m for m in msgs(core)}
    gyro = out["Gyro"]["data"]
    assert out["Gyro"]["device"] == "RomiGyro"
    assert gyro[">rate_z"] == pytest.approx(-90.0)
    assert gyro[">angle_z"] == pytest.approx(-90.0)  # WPILib yaw is clockwise positive
    accel = out["Accel"]["data"]
    assert out["Accel"]["device"] == "BuiltInAccel"
    assert accel[">x"] == pytest.approx(-0.1)
    assert accel[">z"] == pytest.approx(1.0)


def test_buttons_reach_dio_inputs_only_when_configured_as_inputs():
    core = program_with_robot()
    # recorded program: DIO 0 is a DigitalInput, DIO 1..3 are DigitalOutputs (LEDs)
    core.set_buttons(1, 1, 1)
    dio = {m["device"]: m["data"] for m in msgs(core) if m["type"] == "DIO"}
    assert dio == {"0": {"<>value": True}}
    core.set_buttons(0, 1, 1)
    dio = {m["device"]: m["data"] for m in msgs(core) if m["type"] == "DIO"}
    assert dio == {"0": {"<>value": False}}
    feed(core, "DIO", "2", {"<input": True})  # program turns DIO 2 into button C
    core.set_buttons(0, 1, 1)
    assert {m["device"] for m in msgs(core) if m["type"] == "DIO"} == {"2"}


def test_leds_follow_dio_outputs():
    core = program_with_robot()
    change = core.take_led_change()
    # DIO 1, 2, 3 are outputs; the recording ends with yellow (DIO 3) set false
    assert change == (0x07, 0x06)
    assert core.take_led_change() is None
    feed(core, "DIO", "3", {"<>value": True})  # yellow on
    assert core.take_led_change() == (0x07, 0x07)
    feed(core, "DIO", "1", {"<>value": False})  # green off
    assert core.take_led_change() == (0x07, 0x03)


def test_joystick_is_forwarded_as_driver_station_stick():
    core = program_with_robot()
    msgs(core)
    core.set_joy([0.5, -1.0], [1, 0, 1])
    stick = [m for m in msgs(core) if m["type"] == "Joystick"][0]
    assert stick["device"] == "0"
    assert stick["data"] == {">axes": [0.5, -1.0], ">buttons": [True, False, True], ">povs": []}
    assert [m for m in msgs(core) if m["type"] == "Joystick"] == []


def test_no_messages_before_connect_and_reset_on_reconnect():
    core = BridgeCore()
    assert core.pending_messages() == []
    core.on_connect()
    feed(core, "PWM", "0", {"<speed": 0.9})
    core.on_disconnect()
    core.on_connect()
    assert core.wheel_speeds() == (0.0, 0.0)
    assert core.pending_messages() != []  # fresh state is re-announced
