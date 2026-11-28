import math
import struct

from romi_base import kinematics as k


def test_unwrap_delta_across_wrap():
    assert k.unwrap_delta(5, 3) == 2
    assert k.unwrap_delta(-32768 & 0xFFFF, 32767) == 1      # +32767 -> -32768
    assert k.unwrap_delta(32767, -32768 & 0xFFFF) == -1
    # struct-decoded signed values wrap the same way
    assert k.unwrap_delta(-32760, 32760) == 16


def test_twist_straight_and_spin():
    assert k.twist_to_motors(0.25, 0.0, 0.141, 0.5) == (150, 150)
    left, right = k.twist_to_motors(0.0, 1.0, 0.141, 0.5)
    assert left == -right and right > 0                    # CCW: right wheel forward


def test_twist_saturates_keeping_arc():
    left, right = k.twist_to_motors(1.0, 2.0, 0.141, 0.5)
    assert max(abs(left), abs(right)) == 300
    # ratio of wheel speeds is preserved
    want = (1.0 - 2.0 * 0.0705) / (1.0 + 2.0 * 0.0705)
    assert abs(left / right - want) < 0.01


def test_odometry_straight_one_rev():
    o = k.Odometry()
    o.update(1440, 1440, 1.0)
    assert abs(o.x - math.pi * 0.070) < 1e-9 and abs(o.y) < 1e-12
    assert abs(o.v - math.pi * 0.070) < 1e-9


def test_odometry_spin_in_place():
    o = k.Odometry()
    # each wheel travels a quarter of the turning circle -> 90 degrees CCW
    counts = (math.pi * 0.141 / 4) / o.m_per_count
    o.update(-counts, counts, 1.0)
    assert abs(o.theta - math.pi / 2) < 1e-9
    assert abs(o.x) < 1e-12 and abs(o.y) < 1e-12


def test_status_layout_matches_firmware():
    from romi_base.a_star import STATUS_FMT, STATUS_LEN, STATUS_OFF
    assert STATUS_OFF + STATUS_LEN == 46        # struct Data is 46 bytes
    assert struct.calcsize(STATUS_FMT) == 43
