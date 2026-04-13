#!/usr/bin/env python3
"""
Scan decoder node for DDS compression experiments.

Subscribes to /robotN/scan_latent (~320KB Image), decodes to full scan,
publishes reconstructed LaserScan to /robotN/scan_decoded (20MB).

Transport architecture (Docker IPC isolation):
  - This node runs with ipc:container:wallfollowing_robot1 (shares FTG's IPC)
  - encoder -> decoder uses DDS UDP (different IPC namespace from encoder)
  - decoder -> FTG uses DDS SHM (~1ms wall for 20MB, same IPC namespace)

Usage:
  python3 scan_decoder_node.py
  # env vars: ROBOT_INDEX, DECODER_MODEL
"""

import os
import time
import array
import numpy as np
import torch

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, Image

TARGET_H, TARGET_W = 4096, 1280
TARGET_SIZE = TARGET_H * TARGET_W  # 5,242,880
MAX_RANGE = 5.0

# Scan metadata — constant for the race_car sensor config
ANGLE_MIN = -2.35619
ANGLE_MAX = 2.35619
RANGE_MIN = 0.2
RANGE_MAX = 30.0
SCAN_RATE_HZ = 20.0


class ScanDecoder(Node):
    def __init__(self):
        super().__init__('scan_decoder')

        robot_index = int(os.environ.get('ROBOT_INDEX', '1'))
        ns = f'/robot{robot_index}'

        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device = device
        self.get_logger().info(f'Device: {device}')

        # Load TorchScript decoder
        model_path = os.environ.get(
            'DECODER_MODEL',
            '/home/ubuntu/workspace/auna_common/models/scan/decoder_D8_traced.pt')
        self.get_logger().info(f'Loading decoder: {model_path}')
        self.decoder = torch.jit.load(model_path, map_location=device).eval()

        # Warmup deferred to first message (need latent shape)
        self.warmed = False

        # Scan metadata (can be overridden via ROS2 parameters)
        self.num_ranges = self.declare_parameter('num_ranges', TARGET_SIZE).value
        self.angle_min = self.declare_parameter('angle_min', ANGLE_MIN).value
        self.angle_max = self.declare_parameter('angle_max', ANGLE_MAX).value
        self.range_min = self.declare_parameter('range_min', RANGE_MIN).value
        self.range_max = self.declare_parameter('range_max', RANGE_MAX).value
        self.scan_rate = self.declare_parameter('scan_rate', SCAN_RATE_HZ).value
        self.angle_increment = (
            (self.angle_max - self.angle_min) / self.num_ranges)

        # Publisher: decoded scan (RELIABLE, depth=10 — matches FTG subscription)
        self.pub = self.create_publisher(
            LaserScan, f'{ns}/scan_decoded',
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10))

        # Subscriber: latent image (RELIABLE, depth=1 — only latest matters)
        self.create_subscription(
            Image, f'{ns}/scan_latent', self.latent_cb,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST, depth=1))

        self.count = 0
        self.total_ms = 0.0
        self.get_logger().info(
            f'Decoder ready: {ns}/scan_latent -> decode -> {ns}/scan_decoded')

    def _warmup(self, h, w):
        """Run dummy inferences to warm GPU caches."""
        dummy = torch.randn(1, 1, h, w, device=self.device)
        with torch.no_grad():
            for _ in range(5):
                self.decoder(dummy)
        if self.device == 'cuda':
            torch.cuda.synchronize()
        self.warmed = True
        self.get_logger().info(
            f'Decoder warmed up with latent shape ({h}, {w})')

    def latent_cb(self, msg):
        t0 = time.perf_counter()

        h, w = msg.height, msg.width
        if not self.warmed:
            self._warmup(h, w)

        # Image bytes -> tensor (320KB, fast)
        latent_np = np.frombuffer(
            bytes(msg.data), dtype=np.float32).reshape(1, 1, h, w)
        z = torch.from_numpy(latent_np.copy()).to(self.device)

        # Decode
        with torch.no_grad():
            xhat = self.decoder(z)
        if self.device == 'cuda':
            torch.cuda.synchronize()

        # Denormalize: [0,1] -> [0, MAX_RANGE], flatten
        decoded = xhat.squeeze().cpu().numpy() * MAX_RANGE
        decoded_flat = decoded.ravel()[:self.num_ranges].astype(np.float32)

        # Build LaserScan message
        out = LaserScan()
        out.header = msg.header               # original scan timestamp
        out.angle_min = float(self.angle_min)
        out.angle_max = float(self.angle_max)
        out.angle_increment = float(self.angle_increment)
        out.time_increment = 0.0
        out.scan_time = 1.0 / self.scan_rate
        out.range_min = float(self.range_min)
        out.range_max = float(self.range_max)
        out.ranges = array.array('f', decoded_flat.tobytes())
        out.intensities = []
        self.pub.publish(out)

        dt = (time.perf_counter() - t0) * 1000
        self.count += 1
        self.total_ms += dt
        if self.count % 20 == 0:
            self.get_logger().info(
                f'#{self.count}: {dt:.1f} ms wall '
                f'(avg {self.total_ms / self.count:.1f} ms)')


def main():
    rclpy.init()
    node = ScanDecoder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
