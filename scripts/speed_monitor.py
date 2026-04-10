#!/usr/bin/env python3
"""
Speed monitor node for profiling wallfollowing robot.
Runs inside a Docker container, subscribes to /robot1/odom and /robot1/scan,
detects collisions and tracks distance driven.

Usage:
    python3 speed_monitor.py --max-distance 100.0 --collision-threshold 0.21 --timeout 300
Output:
    Prints "elapsed_time,collision_free_distance" to stdout.
    collision_free_distance=0 means no collision (reached max distance).
    collision_free_distance>0 means collision occurred at that distance.
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class SpeedMonitor(Node):
    def __init__(self, max_distance, collision_threshold, timeout):
        super().__init__('speed_monitor')

        self.max_distance = max_distance
        self.collision_threshold = collision_threshold
        self.timeout = timeout

        # Distance tracking
        self.cumulative_distance = 0.0
        self.prev_x = None
        self.prev_y = None

        # Collision detection (lidar)
        self.collision_scan_count = 0
        self.collision_scan_limit = 100  # consecutive scans at 60Hz ~ 1.67s

        # Collision detection (velocity)
        self.stuck_start_time = None
        self.stuck_threshold_velocity = 0.05  # m/s
        self.stuck_duration = 3.0  # seconds

        # State
        self.collision_detected = False
        self.done = False
        self.start_time = None
        self.first_odom_received = False

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/robot1/odom', self.odom_cb, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/robot1/scan', self.scan_cb, 10)

        # Timeout timer (1 Hz check)
        self.timer = self.create_timer(1.0, self.check_timeout)

        self.get_logger().info(
            f'SpeedMonitor started: max_dist={max_distance}m, '
            f'collision_thresh={collision_threshold}m, timeout={timeout}s')

    def scan_cb(self, msg):
        if self.done:
            return

        valid_ranges = [r for r in msg.ranges
                        if not math.isnan(r) and not math.isinf(r) and r > 0.0]
        if not valid_ranges:
            return

        min_range = min(valid_ranges)
        if min_range <= self.collision_threshold:
            self.collision_scan_count += 1
            if self.collision_scan_count >= self.collision_scan_limit:
                self.collision_detected = True
                self.finish()
        else:
            self.collision_scan_count = 0

    def odom_cb(self, msg):
        if self.done:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if not self.first_odom_received:
            self.first_odom_received = True
            self.prev_x = x
            self.prev_y = y
            self.start_time = time.time()
            return

        # Integrate distance
        dx = x - self.prev_x
        dy = y - self.prev_y
        dist = math.sqrt(dx * dx + dy * dy)
        # Filter out teleport jumps (e.g. from robot reset)
        if dist < 1.0:
            self.cumulative_distance += dist
        self.prev_x = x
        self.prev_y = y

        # Check max distance reached
        if self.cumulative_distance >= self.max_distance:
            self.collision_detected = False
            self.finish()
            return

        # Velocity-based stuck detection
        linear_vel = math.sqrt(
            msg.twist.twist.linear.x ** 2 +
            msg.twist.twist.linear.y ** 2)

        if linear_vel < self.stuck_threshold_velocity:
            if self.stuck_start_time is None:
                self.stuck_start_time = time.time()
            elif time.time() - self.stuck_start_time > self.stuck_duration:
                self.collision_detected = True
                self.finish()
        else:
            self.stuck_start_time = None

    def check_timeout(self):
        if self.done:
            return
        if self.start_time and (time.time() - self.start_time) > self.timeout:
            self.get_logger().warn('Timeout reached')
            self.collision_detected = False
            self.finish()

    def finish(self):
        if self.done:
            return
        self.done = True

        elapsed = time.time() - self.start_time if self.start_time else 0.0

        if self.collision_detected:
            collision_free_dist = round(self.cumulative_distance, 2)
        else:
            collision_free_dist = 0

        elapsed = round(elapsed, 2)

        # Print result to stdout for the profiler script to capture
        print(f'{elapsed},{collision_free_dist}', flush=True)
        self.get_logger().info(
            f'Done: elapsed={elapsed}s, distance={self.cumulative_distance:.2f}m, '
            f'collision={"YES" if self.collision_detected else "NO"}')

        # Shutdown
        raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser(description='Speed monitor for profiling')
    parser.add_argument('--max-distance', type=float, default=100.0)
    parser.add_argument('--collision-threshold', type=float, default=0.21)
    parser.add_argument('--timeout', type=float, default=300.0)
    args = parser.parse_args()

    rclpy.init()
    node = SpeedMonitor(args.max_distance, args.collision_threshold, args.timeout)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
