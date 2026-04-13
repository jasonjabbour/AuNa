#!/usr/bin/env python3
"""Minimal pass-through relay: forward /robot1/scan to /robot1/scan_decoded unchanged.
Used to test if the relay overhead (extra subscriber + publisher) causes crashes."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan


class PassThrough(Node):
    def __init__(self):
        super().__init__('passthrough_relay')
        self.pub = self.create_publisher(LaserScan, '/robot1/scan_decoded', 10)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(LaserScan, '/robot1/scan', self.cb, qos)
        self.n = 0
        self.get_logger().info('Pass-through: /robot1/scan -> /robot1/scan_decoded')

    def cb(self, msg):
        self.pub.publish(msg)
        self.n += 1
        if self.n % 10 == 0:
            self.get_logger().info(f'Forwarded {self.n} scans')


def main():
    rclpy.init()
    rclpy.spin(PassThrough())

if __name__ == '__main__':
    main()
