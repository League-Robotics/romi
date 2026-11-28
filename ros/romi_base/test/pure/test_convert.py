import math

import pytest

from romi_base import convert
from romi_link.telemetry import FastFlag, FastTelemetry, SlowTelemetry


def fast(**kw):
    base = dict(rx_time=1.0, report_seq=1, t_ms=0, ack_seq=0, ack_status=0, seg_id=0,
                queue=0, flags=0, enc_l=0, enc_r=0, vel_l=0, vel_r=0, ref_l=0, ref_r=0,
                yaw=0, x=0, y=0, gyro=(0, 0, 0), accel=(0, 0, 0))
    base.update(kw)
    return FastTelemetry(**base)


def slow(**kw):
    base = dict(rx_time=1.0, report_seq=1, battery_mv=7400, buttons=0, crc_errors=0,
                rx_overruns=0, i2c_errors=0, loop_overruns=0, impact_count=0,
                impact_peak=0, skid_count=0, skid_peak=0, uptime_s=5)
    base.update(kw)
    return SlowTelemetry(**base)


def test_odom_units():
    o = convert.odom_values(fast(x=10000, y=-5000, yaw=9000, vel_l=100, vel_r=200), 0.14)
    assert (o.x, o.y) == (1.0, -0.5)
    assert o.yaw == pytest.approx(math.pi / 2)
    assert o.vx == pytest.approx(0.15)
    assert o.wz == pytest.approx(0.1 / 0.14)


def test_quaternion():
    x, y, z, w = convert.quaternion_from_yaw(math.pi)
    assert z == pytest.approx(1.0) and w == pytest.approx(0.0, abs=1e-12)


def test_imu_scaling_constants():
    gyro, accel = convert.imu_values(fast(gyro=(1000, 0, -1000), accel=(0, 16393, 0)))
    # 8.75 mdps/count: 1000 counts = 8.75 dps
    assert gyro[0] == pytest.approx(math.radians(8.75))
    assert gyro[2] == pytest.approx(-math.radians(8.75))
    # 0.061 mg/count: 16393 counts ~ 1 g
    assert accel[1] == pytest.approx(16393 * 0.061e-3 * 9.80665)
    assert accel[1] == pytest.approx(9.8, abs=0.05)


def test_joint_values():
    j = convert.joint_values(fast(enc_l=1440, enc_r=-720, vel_l=350, vel_r=0), 0.07, 1440)
    assert j.positions == (pytest.approx(2 * math.pi), pytest.approx(-math.pi))
    assert j.velocities[0] == pytest.approx(0.35 / 0.035)


def test_encoder_values():
    e = convert.encoder_values(fast(enc_l=5, enc_r=6, vel_l=100, vel_r=-100, ref_l=120, ref_r=-120))
    assert (e.left_count, e.right_count) == (5, 6)
    assert (e.left_velocity, e.right_velocity) == (0.1, -0.1)
    assert (e.left_reference, e.right_reference) == (0.12, -0.12)


def test_battery_buttons():
    s = slow(battery_mv=7412, buttons=0b101)
    assert convert.battery_volts(s) == pytest.approx(7.412)
    assert convert.buttons_list(s) == [1, 0, 1]


def test_estop_flag():
    assert convert.estop_latched(fast(flags=FastFlag.ESTOP_LATCHED | FastFlag.MOVING))
    assert not convert.estop_latched(fast(flags=FastFlag.MOVING))


def test_pose_and_count_len():
    assert convert.pose_to_wire(1.0, -0.5, math.pi / 2) == (10000, -5000, 9000)
    assert convert.count_len_nm(0.07, 1440) == 152716


def test_bump_once_per_event_and_baseline():
    b = convert.BumpTracker()
    assert b.update(slow(impact_count=3, skid_count=1)) == []        # baseline
    assert b.update(slow(impact_count=3, skid_count=1)) == []        # no change
    ev = b.update(slow(impact_count=4, impact_peak=900, skid_count=1))
    assert ev == [convert.BumpEvent(convert.KIND_IMPACT, 4, 900)]
    assert b.update(slow(impact_count=4, impact_peak=900, skid_count=1)) == []
    ev = b.update(slow(impact_count=4, skid_count=2, skid_peak=70))
    assert ev == [convert.BumpEvent(convert.KIND_SKID, 2, 70)]
    both = b.update(slow(impact_count=5, impact_peak=1, skid_count=3, skid_peak=2))
    assert [e.kind for e in both] == [convert.KIND_IMPACT, convert.KIND_SKID]
    # 32U4 reboot: counters drop, re-baseline without events
    assert b.update(slow(impact_count=0, skid_count=0)) == []
    assert b.update(slow(impact_count=1, impact_peak=5)) == [convert.BumpEvent(0, 1, 5)]
