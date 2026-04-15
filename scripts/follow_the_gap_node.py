#!/usr/bin/env python3
"""
Follow-the-Gap reactive wall-following controller (Python port of follow_the_gap.cpp).

Subscribes to LaserScan, publishes AckermannDriveStamped.
Uses MultiThreadedExecutor with separate callback groups for scan and control timer.

Usage:
  python3 follow_the_gap_node.py
  # env vars: ROBOT_INDEX, SCAN_TOPIC
"""

import os
import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

# Parameters (from follow_the_gap.yaml)
MAX_RANGE = 5.0
SAFETY_BUBBLE_RADIUS = 0.3
MIN_GAP_SIZE = 5
MAX_SPEED = 3.5
MIN_SPEED = 2.2
WHEELBASE = 0.32
LOOKAHEAD_TIME = 0.3
MIN_LOOKAHEAD = 0.3
MAX_STEERING_ANGLE = 0.85
CONTROL_RATE = 100.0

# Forward arc ±120°
FWD_ARC = 2.094


class FollowTheGap(Node):
    def __init__(self):
        super().__init__('follow_the_gap')

        robot_index = int(os.environ.get('ROBOT_INDEX', '1'))
        ns = f'/robot{robot_index}'

        # Scan topic: env var override, then default
        scan_topic_name = os.environ.get('SCAN_TOPIC', '') or 'scan_raw'

        # Separate callback groups
        scan_cb_group = MutuallyExclusiveCallbackGroup()
        timer_cb_group = MutuallyExclusiveCallbackGroup()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.scan_lock = threading.Lock()
        self.latest_scan = None

        self.create_subscription(
            LaserScan, f'{ns}/{scan_topic_name}', self.scan_callback, qos,
            callback_group=scan_cb_group)

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, f'{ns}/cmd_vel/wallfollowing', 10)

        period_s = 1.0 / CONTROL_RATE
        self.create_timer(period_s, self.control_loop, callback_group=timer_cb_group)

        self.get_logger().info(
            f'FollowTheGap: {ns}/{scan_topic_name} -> {ns}/cmd_vel/wallfollowing  '
            f'rate={CONTROL_RATE}Hz  max_speed={MAX_SPEED}m/s')

    def scan_callback(self, msg: LaserScan):
        t_recv = time.monotonic_ns()
        t_upstream = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        transport_us = (t_recv - t_upstream) // 1000
        self.get_logger().info(
            f'[PROFILE] node=ftg_recv transport_us={transport_us}',
            throttle_duration_sec=2.0)
        with self.scan_lock:
            self.latest_scan = msg

    def control_loop(self):
        t_start = time.monotonic_ns()
        with self.scan_lock:
            scan = self.latest_scan
        if scan is None:
            return

        ranges_list = scan.ranges
        n = len(ranges_list)
        if n == 0:
            return

        target_angle = self._find_target_angle(scan, ranges_list, n)

        # Pure pursuit steering
        lookahead = max(MIN_LOOKAHEAD, MAX_SPEED * LOOKAHEAD_TIME)
        steering = math.atan2(2.0 * WHEELBASE * math.sin(target_angle), lookahead)
        steering = max(-MAX_STEERING_ANGLE, min(MAX_STEERING_ANGLE, steering))

        # Forward clearance: average range in ±10° cone
        fwd_clearance = MAX_RANGE
        fwd_start = max(0, int((-0.17 - scan.angle_min) / scan.angle_increment))
        fwd_end = min(n - 1, int((0.17 - scan.angle_min) / scan.angle_increment))
        total = 0.0
        count = 0
        for i in range(fwd_start, fwd_end + 1):
            r = ranges_list[i]
            if not (math.isnan(r) or math.isinf(r)) and r > scan.range_min:
                total += min(r, MAX_RANGE)
                count += 1
        if count > 0:
            fwd_clearance = total / count

        # Speed control
        clearance_factor = max(0.0, min(1.0, (fwd_clearance - 1.0) / 4.0))
        steering_factor = 1.0 - abs(steering) / MAX_STEERING_ANGLE
        speed = MIN_SPEED + (MAX_SPEED - MIN_SPEED) * clearance_factor * steering_factor

        t_end = time.monotonic_ns()

        msg = AckermannDriveStamped()
        # Encode wall PUBLISH timestamp for downstream transport measurement
        t_publish = time.monotonic_ns()
        msg.header.stamp.sec = t_publish // 1_000_000_000
        msg.header.stamp.nanosec = t_publish % 1_000_000_000
        msg.drive.speed = speed
        msg.drive.steering_angle = steering
        self.drive_pub.publish(msg)

        processing_us = (t_end - t_start) // 1000
        self.get_logger().info(
            f'[PROFILE] node=ftg processing_us={processing_us}',
            throttle_duration_sec=2.0)

    def _find_target_angle(self, scan, ranges_list, n):
        idx_min = max(0, int((-FWD_ARC - scan.angle_min) / scan.angle_increment))
        idx_max = min(n - 1, int((FWD_ARC - scan.angle_min) / scan.angle_increment))

        # Step 1: Preprocess — clip ranges, replace invalid with 0
        ranges = [0.0] * n
        for i in range(idx_min, idx_max + 1):
            r = ranges_list[i]
            if math.isnan(r) or math.isinf(r) or r < scan.range_min:
                ranges[i] = 0.0
            else:
                ranges[i] = min(r, MAX_RANGE)

        # Step 2: Find nearest obstacle
        nearest_idx = idx_min
        nearest_dist = MAX_RANGE + 1.0
        for i in range(idx_min, idx_max + 1):
            if 0.0 < ranges[i] < nearest_dist:
                nearest_dist = ranges[i]
                nearest_idx = i

        # Step 3: Safety bubble
        if nearest_dist < MAX_RANGE:
            bubble_angle = math.atan2(SAFETY_BUBBLE_RADIUS, nearest_dist)
            bubble_indices = int(bubble_angle / scan.angle_increment)
            start = max(idx_min, nearest_idx - bubble_indices)
            end = min(idx_max, nearest_idx + bubble_indices)
            for i in range(start, end + 1):
                ranges[i] = 0.0

        # Step 4: Find largest contiguous gap
        best_gap_start = idx_min
        best_gap_size = 0
        current_gap_start = -1
        current_gap_size = 0

        for i in range(idx_min, idx_max + 1):
            if ranges[i] > 0.0:
                if current_gap_size == 0:
                    current_gap_start = i
                current_gap_size += 1
            else:
                if current_gap_size > best_gap_size:
                    best_gap_start = current_gap_start
                    best_gap_size = current_gap_size
                current_gap_size = 0

        if current_gap_size > best_gap_size:
            best_gap_start = current_gap_start
            best_gap_size = current_gap_size

        # Step 5: Target selection
        if best_gap_size < MIN_GAP_SIZE:
            # Emergency: steer toward most open side
            left_sum = 0.0
            right_sum = 0.0
            mid = (idx_min + idx_max) // 2
            for i in range(idx_min, idx_max + 1):
                if i < mid:
                    right_sum += ranges[i]
                else:
                    left_sum += ranges[i]
            return 1.0 if left_sum > right_sum else -1.0

        # Range²-weighted center of gap
        weighted_sum = 0.0
        weight_total = 0.0
        for i in range(best_gap_start, best_gap_start + best_gap_size):
            angle = scan.angle_min + i * scan.angle_increment
            w = ranges[i] * ranges[i]
            weighted_sum += angle * w
            weight_total += w

        if weight_total < 1e-6:
            return 0.0

        return weighted_sum / weight_total


def main():
    rclpy.init()
    node = FollowTheGap()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
