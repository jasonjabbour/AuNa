#!/usr/bin/env python3
"""
PointCloud2 to LaserScan converter (Python replacement for pointcloud_to_laserscan).

Subscribes to /{ns}/points (PointCloud2), publishes /{ns}/scan_raw (LaserScan).
Handles FLOAT32, INT16, and INT8 quantized PointCloud2 data using numpy vectorized ops.

Usage:
  python3 pointcloud_to_laserscan_node.py
  # env vars: ROBOT_INDEX
"""

import os
import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField, LaserScan

# Parameters (matching docker-compose CLI values)
TARGET_FRAME = 'laser'
MIN_HEIGHT = -0.05
MAX_HEIGHT = 0.5
ANGLE_MIN = -2.35619
ANGLE_MAX = 2.35619
ANGLE_INCREMENT = 0.003068
SCAN_TIME = 0.1
RANGE_MIN = 0.2
RANGE_MAX = 30.0
USE_INF = True
INF_EPSILON = 1.0

# Structured dtypes for each quantization mode
DTYPE_F32 = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('i', '<f4')])
DTYPE_I16 = np.dtype([('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('i', '<i2')])
DTYPE_I8 = np.dtype([('x', 'i1'), ('y', 'i1'), ('z', 'i1'), ('i', 'i1')])


class PointCloudToLaserScan(Node):
    def __init__(self):
        super().__init__('pointcloud_to_laserscan')

        robot_index = int(os.environ.get('ROBOT_INDEX', '1'))
        ns = f'/robot{robot_index}'

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pub = self.create_publisher(LaserScan, f'{ns}/scan_raw', qos)
        self.create_subscription(PointCloud2, f'{ns}/points', self.callback, qos)

        # Pre-compute number of bins
        self.n_bins = int(math.ceil((ANGLE_MAX - ANGLE_MIN) / ANGLE_INCREMENT))

        self.get_logger().info(
            f'PointCloudToLaserScan: {ns}/points -> {ns}/scan_raw  '
            f'bins={self.n_bins}  angle=[{ANGLE_MIN:.4f}, {ANGLE_MAX:.4f}]')

    def callback(self, msg: PointCloud2):
        t_entry = time.monotonic_ns()
        # Recover Gazebo publish wall timestamp from header stamp (CLOCK_MONOTONIC)
        t_gazebo = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

        # Detect field type
        if msg.fields:
            field_type = msg.fields[0].datatype
        else:
            field_type = PointField.FLOAT32

        # Unpack point data via numpy structured array
        pts = np.frombuffer(msg.data, dtype={
            PointField.FLOAT32: DTYPE_F32,
            PointField.INT16: DTYPE_I16,
            PointField.INT8: DTYPE_I8,
        }.get(field_type, DTYPE_F32))

        # Determine inverse scale for quantized types
        if field_type == PointField.INT16:
            inv_scale = 0.001
        elif field_type == PointField.INT8:
            inv_scale = 0.25
        else:
            inv_scale = 1.0

        # Work in quantized space for filtering — avoid per-point dequantization
        qx = pts['x'].astype(np.float64)
        qy = pts['y'].astype(np.float64)
        qz = pts['z'].astype(np.float64)

        # Initialize scan ranges
        if USE_INF:
            scan_ranges = np.full(self.n_bins, np.inf)
        else:
            scan_ranges = np.full(self.n_bins, RANGE_MAX + INF_EPSILON)

        # Height filter in quantized space (compare against scaled thresholds)
        z_min_q = MIN_HEIGHT / inv_scale if inv_scale != 1.0 else MIN_HEIGHT
        z_max_q = MAX_HEIGHT / inv_scale if inv_scale != 1.0 else MAX_HEIGHT
        height_mask = (qz >= z_min_q) & (qz <= z_max_q)
        if field_type == PointField.FLOAT32:
            height_mask &= ~(np.isnan(qx) | np.isnan(qy) | np.isnan(qz))

        qx = qx[height_mask]
        qy = qy[height_mask]

        # atan2 is scale-invariant — no dequantization needed
        angles = np.arctan2(qy, qx)
        angle_mask = (angles >= ANGLE_MIN) & (angles <= ANGLE_MAX)

        # range = hypot(qx, qy) * inv_scale — one multiply after hypot
        ranges_q = np.hypot(qx, qy)
        range_min_q = RANGE_MIN / inv_scale if inv_scale != 1.0 else RANGE_MIN
        range_max_q = RANGE_MAX / inv_scale if inv_scale != 1.0 else RANGE_MAX
        range_mask = (ranges_q >= range_min_q) & (ranges_q <= range_max_q)

        valid = angle_mask & range_mask
        angles = angles[valid]
        ranges = ranges_q[valid] * inv_scale  # dequantize only surviving points

        # Bin into LaserScan — keep minimum range per bin
        bin_indices = ((angles - ANGLE_MIN) / ANGLE_INCREMENT).astype(np.intp)
        np.clip(bin_indices, 0, self.n_bins - 1, out=bin_indices)
        np.minimum.at(scan_ranges, bin_indices, ranges)

        t_processed = time.monotonic_ns()

        # Build and publish LaserScan message
        scan = LaserScan()
        scan.header.frame_id = TARGET_FRAME
        # Encode wall-time PUBLISH timestamp for downstream transport measurement
        t_publish = time.monotonic_ns()
        scan.header.stamp.sec = t_publish // 1_000_000_000
        scan.header.stamp.nanosec = t_publish % 1_000_000_000
        scan.angle_min = ANGLE_MIN
        scan.angle_max = ANGLE_MAX
        scan.angle_increment = ANGLE_INCREMENT
        scan.time_increment = 0.0
        scan.scan_time = SCAN_TIME
        scan.range_min = RANGE_MIN
        scan.range_max = RANGE_MAX
        scan.ranges = scan_ranges.astype(np.float32).tolist()
        self.pub.publish(scan)

        processing_us = (t_processed - t_entry) // 1000
        gz_transport_us = (t_entry - t_gazebo) // 1000
        self.get_logger().info(
            f'[PROFILE] node=pc2scan gz_transport_us={gz_transport_us} '
            f'processing_us={processing_us} points={len(pts)}',
            throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = PointCloudToLaserScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
