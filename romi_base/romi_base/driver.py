"""romi_base: ROS 2 driver for the Pololu Romi 32U4 (replaces WPILib).

Subscribes  cmd_vel  (geometry_msgs/Twist)
Publishes   odom     (nav_msgs/Odometry), TF odom -> base_link
            battery  (sensor_msgs/BatteryState)
            buttons  (std_msgs/UInt8MultiArray: A, B, C as 0/1)
Subscribes  play     (std_msgs/String: PololuBuzzer notes, e.g. "l16ceg>c")

Topic names are relative, so run it in a namespace (romi-base.service uses
/<hostname>) to keep several Romis apart. Frame names get the same prefix.

The robot stops if cmd_vel goes quiet for cmd_timeout seconds, and the
firmware stops it on its own if this node stops talking for 0.5 s.
"""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry as OdometryMsg
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, UInt8MultiArray
from tf2_ros import TransformBroadcaster

from . import kinematics
from .a_star import FW_MAGIC, AStar


class RomiBase(Node):
    def __init__(self):
        super().__init__('romi_base')
        p = self.declare_parameter
        self.bus_num = p('i2c_bus', 1).value
        self.rate = p('rate', 50.0).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.wheel_diameter = p('wheel_diameter', kinematics.WHEEL_DIAMETER_M).value
        self.track_width = p('track_width', kinematics.TRACK_WIDTH_M).value
        self.counts_per_rev = p('counts_per_rev', kinematics.COUNTS_PER_REV).value
        # Wheel speed at full motor command. Open loop and battery dependent:
        # measure it (drive at a known command, read odom) and set it per robot.
        self.max_wheel_speed = p('max_wheel_speed', 0.5).value
        self.publish_tf = p('publish_tf', True).value
        prefix = p('frame_prefix', '').value
        self.odom_frame = prefix + 'odom'
        self.base_frame = prefix + 'base_link'

        self.odom = kinematics.Odometry(self.wheel_diameter, self.track_width,
                                        self.counts_per_rev)
        self.cmd = (0.0, 0.0)
        self.last_cmd_time = 0.0
        self.last_enc = None
        self.last_t = None
        self.errors = 0
        self.checked_fw = False

        self.romi = AStar(bus=self.bus_num)

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(String, 'play', self.on_play, 10)
        self.odom_pub = self.create_publisher(OdometryMsg, 'odom', 10)
        self.batt_pub = self.create_publisher(BatteryState, 'battery', 10)
        self.btn_pub = self.create_publisher(UInt8MultiArray, 'buttons', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(1.0, self.publish_battery)
        self.battery_mv = 0
        self.get_logger().info(
            f'romi_base on i2c-{self.bus_num}: track {self.track_width} m, '
            f'wheel {self.wheel_diameter} m, max {self.max_wheel_speed} m/s')

    def on_cmd_vel(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def on_play(self, msg):
        try:
            self.romi.play_notes(msg.data)
        except OSError as e:
            self.get_logger().warn(f'play failed: {e}')

    def tick(self):
        now = time.monotonic()
        linear, angular = self.cmd
        if now - self.last_cmd_time > self.cmd_timeout:
            linear = angular = 0.0
        left, right = kinematics.twist_to_motors(
            linear, angular, self.track_width, self.max_wheel_speed)
        try:
            self.romi.set_motors(left, right)
            s = self.romi.read_status()
        except OSError as e:
            self.errors += 1
            if self.errors in (1, 10) or self.errors % 500 == 0:
                self.get_logger().warn(f'I2C error #{self.errors}: {e}')
            return
        self.errors = 0

        if not self.checked_fw:
            self.checked_fw = True
            if s.magic != FW_MAGIC:
                self.get_logger().error(
                    'The 32U4 is not running romi_ros_fw (still WPILib?). '
                    'Flash it: sudo romi-flash-firmware')
            else:
                self.get_logger().info(f'romi_ros_fw v{s.version} answering')

        self.battery_mv = s.battery_mv
        self.btn_pub.publish(UInt8MultiArray(data=[int(b) for b in s.buttons]))

        if self.last_enc is None:
            self.last_enc, self.last_t = (s.left, s.right), now
            return
        dl = kinematics.unwrap_delta(s.left, self.last_enc[0])
        dr = kinematics.unwrap_delta(s.right, self.last_enc[1])
        dt = now - self.last_t
        self.last_enc, self.last_t = (s.left, s.right), now
        x, y, th = self.odom.update(dl, dr, dt)
        self.publish_odom(x, y, th)

    def publish_odom(self, x, y, th):
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(th / 2.0), math.cos(th / 2.0)
        m = OdometryMsg()
        m.header.stamp = stamp
        m.header.frame_id = self.odom_frame
        m.child_frame_id = self.base_frame
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        m.pose.pose.orientation.z = qz
        m.pose.pose.orientation.w = qw
        m.twist.twist.linear.x = self.odom.v
        m.twist.twist.angular.z = self.odom.w
        self.odom_pub.publish(m)
        if self.tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)

    def publish_battery(self):
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = self.battery_mv / 1000.0
        b.present = self.battery_mv > 0
        b.cell_count = 6
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_NIMH
        b.percentage = float('nan')
        self.batt_pub.publish(b)

    def stop(self):
        try:
            self.romi.set_motors(0, 0)
        except OSError:
            pass
        self.romi.close()


def main(args=None):
    rclpy.init(args=args)
    node = RomiBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
