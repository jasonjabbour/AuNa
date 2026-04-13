#!/usr/bin/env python3
"""
Scan encoder node for DDS compression experiments.

Subscribes to /robotN/scan (20MB LaserScan), encodes to latent (~320KB),
publishes as sensor_msgs/Image to /robotN/scan_latent.

Transport architecture (Docker IPC isolation):
  - This node runs with ipc:host (same as Gazebo)
  - sensor -> encoder uses DDS SHM (~1ms wall for 20MB)
  - encoder -> decoder uses DDS UDP (different IPC namespace)

Usage:
  python3 scan_encoder_node.py
  # env vars: ROBOT_INDEX, ENCODER_MODEL
"""

import os
import time
import numpy as np
import torch

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, Image

TARGET_H, TARGET_W = 4096, 1280
TARGET_SIZE = TARGET_H * TARGET_W  # 5,242,880
MAX_RANGE = 5.0


class ScanEncoder(Node):
    def __init__(self):
        super().__init__('scan_encoder')

        robot_index = int(os.environ.get('ROBOT_INDEX', '1'))
        ns = f'/robot{robot_index}'

        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device = device
        self.get_logger().info(f'Device: {device}')

        # Load TorchScript encoder
        model_path = os.environ.get(
            'ENCODER_MODEL',
            '/home/ubuntu/workspace/auna_common/models/scan/encoder_D8_traced.pt')
        self.get_logger().info(f'Loading encoder: {model_path}')
        self.encoder = torch.jit.load(model_path, map_location=device).eval()

        # GPU warmup
        self.get_logger().info('Warming up...')
        dummy = torch.randn(1, 1, TARGET_H, TARGET_W, device=device)
        with torch.no_grad():
            for _ in range(5):
                self.encoder(dummy)
        if device == 'cuda':
            torch.cuda.synchronize()
        self.get_logger().info('Encoder warmed up')

        # Publisher: latent as Image (RELIABLE to match decoder subscription)
        self.pub = self.create_publisher(
            Image, f'{ns}/scan_latent',
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=2))

        # Subscriber: raw scan (BEST_EFFORT depth=1 to always get freshest)
        self.create_subscription(
            LaserScan, f'{ns}/scan', self.scan_cb,
            QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST, depth=1))

        self.count = 0
        self.total_ms = 0.0
        self.get_logger().info(
            f'Encoder ready: {ns}/scan -> encode -> {ns}/scan_latent')

    def scan_cb(self, msg):
        t0 = time.perf_counter()

        # Zero-copy view of ranges from the ROS message
        ranges = np.frombuffer(msg.ranges, dtype=np.float32)
        n = len(ranges)

        # Pad or truncate to TARGET_SIZE
        if n < TARGET_SIZE:
            ranges = np.concatenate(
                [ranges, np.zeros(TARGET_SIZE - n, dtype=np.float32)])
        elif n > TARGET_SIZE:
            ranges = ranges[:TARGET_SIZE]

        # Normalize: clip to [0, MAX_RANGE] then scale to [0, 1]
        x_np = np.clip(ranges, 0.0, MAX_RANGE) / MAX_RANGE

        # Reshape to (1, 1, H, W) tensor, transfer to GPU
        x = torch.from_numpy(
            x_np.reshape(1, 1, TARGET_H, TARGET_W)).to(self.device)

        # Encode
        with torch.no_grad():
            z = self.encoder(x)
        if self.device == 'cuda':
            torch.cuda.synchronize()

        # Publish latent as sensor_msgs/Image
        z_cpu = z.squeeze().cpu().numpy().astype(np.float32)
        img = Image()
        img.header = msg.header          # preserve original scan timestamp
        img.height = z_cpu.shape[0]
        img.width = z_cpu.shape[1]
        img.encoding = '32FC1'           # single-channel float32
        img.is_bigendian = 0
        img.step = z_cpu.shape[1] * 4    # bytes per row
        img.data = z_cpu.tobytes()
        self.pub.publish(img)

        dt = (time.perf_counter() - t0) * 1000
        self.count += 1
        self.total_ms += dt
        if self.count % 20 == 0:
            self.get_logger().info(
                f'#{self.count}: {dt:.1f} ms wall '
                f'(avg {self.total_ms / self.count:.1f} ms), '
                f'latent {z_cpu.shape} = {len(img.data) // 1024} KB')


def main():
    rclpy.init()
    node = ScanEncoder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
