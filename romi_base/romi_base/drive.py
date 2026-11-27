"""romi_drive: drive the Romi for a fixed time, then stop.

    ros2 run romi_base romi_drive LINEAR ANGULAR SECONDS [--ns /romi]

LINEAR is m/s (forward +), ANGULAR is rad/s (counter-clockwise +). Publishes
cmd_vel at 20 Hz for SECONDS, then a few zero commands. The driver also stops
on its own if cmd_vel goes quiet, so a killed run cannot leave it driving.
"""

import argparse
import time

import rclpy
from geometry_msgs.msg import Twist


def main(args=None):
    ap = argparse.ArgumentParser(prog='romi_drive')
    ap.add_argument('linear', type=float)
    ap.add_argument('angular', type=float)
    ap.add_argument('seconds', type=float)
    ap.add_argument('--ns', default='/romi', help='robot namespace (default /romi)')
    a, ros_args = ap.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = rclpy.create_node('romi_drive')
    pub = node.create_publisher(Twist, a.ns.rstrip('/') + '/cmd_vel', 10)

    # Give discovery a moment so the first messages are not lost.
    t_end = time.monotonic() + 1.0
    while time.monotonic() < t_end and pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if pub.get_subscription_count() == 0:
        node.get_logger().warn('no subscriber on cmd_vel (is romi-base running?)')

    msg = Twist()
    msg.linear.x = a.linear
    msg.angular.z = a.angular
    stop = Twist()
    try:
        t_end = time.monotonic() + a.seconds
        while time.monotonic() < t_end:
            pub.publish(msg)
            time.sleep(0.05)
    finally:
        for _ in range(5):
            pub.publish(stop)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
