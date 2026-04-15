#!/usr/bin/env python3
"""
Laser scan filter node (Python replacement for laser_filters scan_to_scan_filter_chain).

Applies range filter [0.2, 5.0] and angular bounds filter [±135°].
Subscribes to /{ns}/scan_raw, publishes to /{ns}/scan.

Usage:
  python3 laser_filter_node.py
  # env vars: ROBOT_INDEX
"""

import os
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan

# Filter parameters (from laser_filters.yaml)
RANGE_MIN = 0.2
RANGE_MAX = 5.0
ANGLE_MIN = -2.35619   # -135 deg
ANGLE_MAX = 2.35619    # +135 deg


class LaserFilter(Node):
    def __init__(self):
        super().__init__('laser_filter')

        robot_index = int(os.environ.get('ROBOT_INDEX', '1'))
        ns = f'/robot{robot_index}'

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pub = self.create_publisher(LaserScan, f'{ns}/scan', qos)
        self.create_subscription(LaserScan, f'{ns}/scan_raw', self.callback, qos)

        self.get_logger().info(
            f'LaserFilter: {ns}/scan_raw -> {ns}/scan  '
            f'range=[{RANGE_MIN}, {RANGE_MAX}]  angle=[{ANGLE_MIN:.4f}, {ANGLE_MAX:.4f}]')

    def callback(self, msg: LaserScan):
        t_entry = time.monotonic_ns()
        # Recover upstream wall timestamp from header stamp
        t_upstream = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

        ranges = np.array(msg.ranges, dtype=np.float32)

        # Filter 1: range filter — set out-of-range values to inf
        bad = np.isnan(ranges) | np.isinf(ranges) | (ranges < RANGE_MIN) | (ranges > RANGE_MAX)
        ranges[bad] = float('inf')

        # Filter 2: angular bounds filter — set rays outside ±135° to inf
        n = len(ranges)
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
        out_of_bounds = (angles < ANGLE_MIN) | (angles > ANGLE_MAX)
        ranges[out_of_bounds] = float('inf')

        t_processed = time.monotonic_ns()

        # Publish filtered scan — stamp OWN publish time for downstream transport measurement
        out = LaserScan()
        t_publish = time.monotonic_ns()
        out.header.frame_id = msg.header.frame_id
        out.header.stamp.sec = t_publish // 1_000_000_000
        out.header.stamp.nanosec = t_publish % 1_000_000_000
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges.tolist()
        out.intensities = msg.intensities
        self.pub.publish(out)

        transport_us = (t_entry - t_upstream) // 1000
        processing_us = (t_processed - t_entry) // 1000
        self.get_logger().info(
            f'[PROFILE] node=filter transport_us={transport_us} processing_us={processing_us}',
            throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = LaserFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
