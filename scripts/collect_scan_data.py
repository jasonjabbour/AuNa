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
        self.intensities_list = []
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

        # Store ranges and intensities as float32
        self.ranges_list.append(np.array(msg.ranges, dtype=np.float32))
        self.intensities_list.append(np.array(msg.intensities, dtype=np.float32))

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
        intensities = np.stack(node.intensities_list)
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

        # Save as separate .npy files to avoid CRC corruption in large npz
        out_base = output.replace('.npz', '')
        out_dir = os.path.dirname(output)
        os.makedirs(out_dir, exist_ok=True)

        total_bytes = ranges.nbytes + intensities.nbytes
        node.get_logger().info(
            f'Saving ranges {ranges.shape} + intensities {intensities.shape} '
            f'({total_bytes / 1e9:.2f} GB) as separate .npy files ...')

        ranges_path = out_base + '_ranges.npy'
        intensities_path = out_base + '_intensities.npy'
        meta_path = out_base + '_meta.npz'

        np.save(ranges_path, ranges)
        np.save(intensities_path, intensities)
        np.savez(meta_path,
                 angles=angles,
                 timestamps=timestamps,
                 metadata_json=json.dumps(meta))

        total_size = (os.path.getsize(ranges_path) +
                      os.path.getsize(intensities_path) +
                      os.path.getsize(meta_path))
        node.get_logger().info(
            f'Saved: {out_base}_*.npy ({total_size / 1e6:.1f} MB on disk)')

        # Print machine-readable summary to stdout
        print(json.dumps({
            'num_scans': n,
            'samples_per_scan': int(ranges.shape[1]),
            'shape': list(ranges.shape),
            'raw_size_gb': round(total_bytes / 1e9, 2),
            'file_size_mb': round(total_size / 1e6, 1),
            'output_base': out_base,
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
