#!/usr/bin/env python3
"""hw_test.py: exercise the Romi 32U4 over I2C directly, no ROS.

    python3 hw_test.py [--speed 120] [--secs 1.0]

Needs romi_ros_fw on the 32U4 and romi-base STOPPED (it owns the bus):
    sudo systemctl stop romi-base

Checks, in order: firmware magic/version, battery, buttons, LEDs, buzzer,
then each wheel forward and back, printing encoder counts and wheel speed.
Put the robot on a stand first.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'romi_base'))
from romi_base.a_star import FW_MAGIC, AStar          # noqa: E402
from romi_base import kinematics as k                 # noqa: E402

M_PER_COUNT = math.pi * k.WHEEL_DIAMETER_M / k.COUNTS_PER_REV


def run(romi, left, right, secs, hz=50):
    """Drive at (left, right) for secs, feeding the watchdog. Returns encoder deltas."""
    s0 = romi.read_status()
    t_end = time.monotonic() + secs
    while time.monotonic() < t_end:
        romi.set_motors(left, right)
        time.sleep(1 / hz)
    s1 = romi.read_status()
    romi.set_motors(0, 0)
    return (k.unwrap_delta(s1.left, s0.left), k.unwrap_delta(s1.right, s0.right))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--speed', type=int, default=120, help='motor command, -300..300')
    ap.add_argument('--secs', type=float, default=1.0)
    a = ap.parse_args()

    romi = AStar(bus=a.bus)
    try:
        s = romi.read_status()
        print(f'firmware: magic {chr(s.magic)!r} (want {chr(FW_MAGIC)!r}) version {s.version}')
        if s.magic != FW_MAGIC:
            sys.exit('32U4 is not running romi_ros_fw; run: sudo romi-flash-firmware')
        print(f'battery: {s.battery_mv} mV  (6 x NiMH: ~7.2 V nominal; ~0 means switch off/USB only)')
        print(f'buttons A,B,C: {[int(b) for b in s.buttons]}')
        print(f'encoders: left {s.left} right {s.right}')

        print('LEDs: yellow, green, red ...')
        for leds in [(1, 0, 0), (0, 1, 0), (0, 0, 1), (0, 0, 0)]:
            romi.set_leds(*leds)
            time.sleep(0.3)
        print('buzzer ...')
        romi.play_notes('l16cegc')
        time.sleep(0.6)

        print(f'wheels at command {a.speed} for {a.secs}s each:')
        for name, l, r in [('left fwd', a.speed, 0), ('left back', -a.speed, 0),
                           ('right fwd', 0, a.speed), ('right back', 0, -a.speed),
                           ('both fwd', a.speed, a.speed)]:
            dl, dr = run(romi, l, r, a.secs)
            vl, vr = dl * M_PER_COUNT / a.secs, dr * M_PER_COUNT / a.secs
            print(f'  {name:10s} enc dL={dl:+6d} dR={dr:+6d}   '
                  f'v L={vl:+.3f} R={vr:+.3f} m/s')
            time.sleep(0.3)
        s = romi.read_status()
        print(f'battery under load done: {s.battery_mv} mV')
    finally:
        romi.set_motors(0, 0)
        romi.set_leds(0, 0, 0)
        romi.close()


if __name__ == '__main__':
    main()
