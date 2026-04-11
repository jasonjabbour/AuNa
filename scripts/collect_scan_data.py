#!/usr/bin/env python3
"""
Collect LaserScan data for autoencoder training.
Subscribes to /robot1/scan, saves range arrays as compressed numpy .npz.

Runs inside the gazebo Docker container where ROS2 topics are accessible.

Usage:
    python3 collect_scan_data.py --max-scans 200 --output /path/to/output.npz
    python3 collect_scan_data.py --max-scans 500 --timeout 120
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
import numpy as np
import time
import sys
import json
import os


class ScanCollector(Node):
    def __init__(self, max_scans):
        super().__init__('scan_collector')
        self.max_scans = max_scans
        self.ranges_list = []
        self.timestamps = []
        self.metadata = None
        self.done = False

        # BEST_EFFORT QoS: lighter DDS overhead, dropped frames are acceptable
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(LaserScan, '/robot1/scan', self.cb, qos)
        self.get_logger().info(f'Waiting for scans on /robot1/scan (BEST_EFFORT, collecting up to {max_scans})...')

    def cb(self, msg):
        if self.done:
            return

        # Capture metadata from first scan
        if self.metadata is None:
            self.metadata = {
                'angle_min': float(msg.angle_min),
                'angle_max': float(msg.angle_max),
                'angle_increment': float(msg.angle_increment),
                'range_min': float(msg.range_min),
                'range_max': float(msg.range_max),
                'num_samples': len(msg.ranges),
                'msg_size_bytes': len(msg.ranges) * 4 * 2 + 48,
            }
            self.get_logger().info(
                f'First scan received: {len(msg.ranges)} samples, '
                f'angle [{msg.angle_min:.3f}, {msg.angle_max:.3f}] rad, '
                f'range [{msg.range_min:.1f}, {msg.range_max:.1f}] m, '
                f'~{self.metadata["msg_size_bytes"] / 1e6:.1f} MB per message')

        # Store ranges as float32
        self.ranges_list.append(np.array(msg.ranges, dtype=np.float32))

        # Store sim-time timestamp
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.timestamps.append(t)

        n = len(self.ranges_list)
        if n % 50 == 0:
            self.get_logger().info(f'  Collected {n}/{self.max_scans} scans')

        if n >= self.max_scans:
            self.done = True
            self.get_logger().info(f'Target reached: {n} scans collected')


def main():
    max_scans = 200
    output = '/home/ubuntu/workspace/traces/scan_data.npz'
    timeout = 300.0

    for i, arg in enumerate(sys.argv):
        if arg == '--max-scans' and i + 1 < len(sys.argv):
            max_scans = int(sys.argv[i + 1])
        if arg == '--output' and i + 1 < len(sys.argv):
            output = sys.argv[i + 1]
        if arg == '--timeout' and i + 1 < len(sys.argv):
            timeout = float(sys.argv[i + 1])

    rclpy.init()
    node = ScanCollector(max_scans)

    t0 = time.monotonic()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            elapsed = time.monotonic() - t0
            if elapsed > timeout:
                node.get_logger().warn(
                    f'Timeout after {timeout:.0f}s wall, collected {len(node.ranges_list)} scans')
                break
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')

    n = len(node.ranges_list)
    if n > 0:
        node.get_logger().info(f'Stacking {n} scans into array...')
        ranges = np.stack(node.ranges_list)
        timestamps = np.array(node.timestamps, dtype=np.float64)

        # Precompute angle array for convenience
        meta = node.metadata
        angles = np.linspace(
            meta['angle_min'], meta['angle_max'],
            meta['num_samples'], dtype=np.float32)

        # Add collection info to metadata
        meta['num_scans_collected'] = n
        meta['collection_wall_time_s'] = round(time.monotonic() - t0, 2)
        meta['collection_timestamp'] = time.strftime('%Y-%m-%d %H:%M:%S')

        os.makedirs(os.path.dirname(output), exist_ok=True)

        node.get_logger().info(
            f'Saving {ranges.shape} ({ranges.nbytes / 1e9:.2f} GB) to {output} ...')
        # Use uncompressed npz to avoid CRC corruption on large arrays
        np.savez(
            output,
            ranges=ranges,           # (N, M) float32 - the training data
            angles=angles,           # (M,)   float32 - ray angles in radians
            timestamps=timestamps,   # (N,)   float64 - sim-time per scan
            metadata_json=json.dumps(meta),
        )

        file_size = os.path.getsize(output)
        node.get_logger().info(
            f'Saved: {output} ({file_size / 1e6:.1f} MB on disk)')

        # Print machine-readable summary to stdout
        print(json.dumps({
            'num_scans': n,
            'samples_per_scan': int(ranges.shape[1]),
            'shape': list(ranges.shape),
            'raw_size_gb': round(ranges.nbytes / 1e9, 2),
            'file_size_mb': round(file_size / 1e6, 1),
            'output': output,
        }))
    else:
        node.get_logger().error('No scans collected!')
        print(json.dumps({'error': 'No scans collected'}))

    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
