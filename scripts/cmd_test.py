#!/usr/bin/env python3
"""
DDSM115 Command Test Script

Publishes WheelVel commands in a cyclic sequence and logs RawOdom feedback.
Similar to odom_test.py but communicates via ROS2 topics instead of raw serial.
"""

import rclpy
from rclpy.node import Node
from ddsm115_driver.msg import WheelVel, RawOdom


class CmdTestNode(Node):

    def __init__(self):
        super().__init__('cmd_test_node')

        # RPM sequence to cycle through
        self.rpm_sequence = [50, -50, 100, -100]
        self.seq_idx = 0
        self.cmd_interval = 3.0  # seconds between velocity changes

        # Publisher
        self.pub_vel = self.create_publisher(WheelVel, 'wheel_vel', 10)

        # Subscriber for feedback
        self.sub_odom = self.create_subscription(
            RawOdom, 'raw_odom', self.odom_callback, 10)

        # Timer to send velocity commands periodically
        self.cmd_timer = self.create_timer(self.cmd_interval, self.cmd_callback)

        # Send first command immediately
        self.cmd_callback()

        self.get_logger().info(
            f'Running test sequence: {self.rpm_sequence} '
            f'(interval={self.cmd_interval}s)')

    def cmd_callback(self):
        msg = WheelVel()
        msg.left_rpm = self.rpm_sequence[self.seq_idx % len(self.rpm_sequence)]
        msg.right_rpm = self.rpm_sequence[(self.seq_idx + 1) % len(self.rpm_sequence)]
        self.pub_vel.publish(msg)
        self.get_logger().info(f'[TX] VEL_CMD: L={msg.left_rpm}, R={msg.right_rpm}')
        self.seq_idx += 1

    def odom_callback(self, msg: RawOdom):
        self.get_logger().info(
            f'[RX] STATUS: L={msg.left_actual_rpm:4d}/{msg.left_cmd_rpm:4d}  '
            f'R={msg.right_actual_rpm:4d}/{msg.right_cmd_rpm:4d}')


def main(args=None):
    rclpy.init(args=args)
    node = CmdTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Stopping...')
    finally:
        # Send zero velocity before shutting down
        stop_msg = WheelVel()
        stop_msg.left_rpm = 0
        stop_msg.right_rpm = 0
        node.pub_vel.publish(stop_msg)
        node.get_logger().info('Sent zero velocity. Done.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
