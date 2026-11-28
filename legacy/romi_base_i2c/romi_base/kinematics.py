"""Differential-drive math for the Romi, free of ROS and I2C so it can be tested."""

import math

# Pololu Romi hardware (product 3500 wheels, 120:1 gearmotors, 12 CPR encoders).
WHEEL_DIAMETER_M = 0.070
TRACK_WIDTH_M = 0.141          # WPILib's figure; scrub makes the effective value larger
COUNTS_PER_REV = 1440          # 12 counts/motor rev x 120:1
MAX_MOTOR = 300                # Romi32U4Motors::setSpeeds range without turbo


def unwrap_delta(new, old):
    """Signed change between two int16 encoder readings, across the wrap."""
    return ((new - old + 0x8000) & 0xFFFF) - 0x8000


def twist_to_motors(linear, angular, track_width, max_wheel_speed,
                    max_motor=MAX_MOTOR):
    """Twist (m/s, rad/s) -> (left, right) motor commands in -max_motor..max_motor.

    Open loop: max_wheel_speed is the wheel speed (m/s) the motors reach at
    max_motor. If either wheel would exceed it, both are scaled down together
    so the robot still turns along the commanded arc.
    """
    left = linear - angular * track_width / 2.0
    right = linear + angular * track_width / 2.0
    peak = max(abs(left), abs(right))
    if peak > max_wheel_speed:
        left *= max_wheel_speed / peak
        right *= max_wheel_speed / peak
    scale = max_motor / max_wheel_speed

    def cmd(v):
        return max(-max_motor, min(max_motor, int(round(v * scale))))

    return cmd(left), cmd(right)


class Odometry:
    """Integrates wheel encoder deltas into an (x, y, theta) pose."""

    def __init__(self, wheel_diameter=WHEEL_DIAMETER_M, track_width=TRACK_WIDTH_M,
                 counts_per_rev=COUNTS_PER_REV):
        self.m_per_count = math.pi * wheel_diameter / counts_per_rev
        self.track_width = track_width
        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0

    def update(self, d_left_counts, d_right_counts, dt):
        dl = d_left_counts * self.m_per_count
        dr = d_right_counts * self.m_per_count
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.track_width
        # Midpoint integration: move along the average heading of the step.
        mid = self.theta + dth / 2.0
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.theta = math.atan2(math.sin(self.theta + dth), math.cos(self.theta + dth))
        if dt > 0:
            self.v = ds / dt
            self.w = dth / dt
        return self.x, self.y, self.theta
