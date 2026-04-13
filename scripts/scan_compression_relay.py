#!/usr/bin/env python3
"""
Scan compression relay node.

Subscribes to /robot1/scan, runs autoencoder encode→decode on GPU,
publishes reconstructed scan to /robot1/scan_decoded.

Proves that FTG can drive safely using autoencoder-reconstructed scans.

Usage (inside gazebo container):
    python3 /home/ubuntu/workspace/scripts/scan_compression_relay.py \
        --encoder /home/ubuntu/workspace/models_scan_enc.pth \
        --decoder /home/ubuntu/workspace/models_scan_dec.pth \
        --downsample-factor 8
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
import numpy as np
import array
import sys
import time

import torch
import torch.nn as nn
import torch.nn.functional as F


# ── Model architecture (must match train_scan.py) ────────────────
class DepthwiseSeparableConv(nn.Module):
    def __init__(self, in_ch, out_ch, stride=1):
        super().__init__()
        self.depthwise = nn.Conv2d(in_ch, in_ch, 3, stride=stride,
                                    padding=1, groups=in_ch, bias=False)
        self.pointwise = nn.Conv2d(in_ch, out_ch, 1, bias=True)
        self.act = nn.ReLU(inplace=True)

    def forward(self, x):
        return self.act(self.pointwise(self.depthwise(x)))


class Encoder(nn.Module):
    def __init__(self, in_channels=1, latent_channels=1, downsample_factor=4):
        super().__init__()
        self.downsample_factor = downsample_factor
        self.layers = nn.ModuleList()
        self.layers.append(nn.Sequential(
            nn.Conv2d(in_channels, 16, 3, stride=2, padding=1),
            nn.ReLU(inplace=True)))
        current_ch, d = 16, downsample_factor // 2
        while d > 1:
            next_ch = min(current_ch * 2, 128)
            self.layers.append(DepthwiseSeparableConv(current_ch, next_ch, stride=2))
            current_ch = next_ch
            d //= 2
        self.to_latent = nn.Conv2d(current_ch, latent_channels, 1)

    def forward(self, x):
        D = self.downsample_factor
        h, w = x.shape[-2:]
        pad_h = (D - (h % D)) % D
        pad_w = (D - (w % D)) % D
        if pad_h or pad_w:
            x = F.pad(x, (0, pad_w, 0, pad_h), mode="reflect")
        for layer in self.layers:
            x = layer(x)
        return self.to_latent(x)


class Decoder(nn.Module):
    def __init__(self, latent_channels=1, out_channels=1, mid_ch=32):
        super().__init__()
        self.process = nn.Sequential(
            nn.Conv2d(latent_channels, mid_ch, 3, padding=1),
            nn.ReLU(inplace=True),
            nn.Conv2d(mid_ch, mid_ch, 3, padding=1),
            nn.ReLU(inplace=True),
            nn.Conv2d(mid_ch, out_channels, 3, padding=1),
            nn.Sigmoid())

    def forward(self, z, target_h=None, target_w=None):
        x = self.process(z)
        if target_h and target_w:
            x = F.interpolate(x, size=(target_h, target_w),
                              mode='bilinear', align_corners=False)
        return x


# ── Constants ─────────────────────────────────────────────────────
TARGET_H, TARGET_W = 4096, 1280
TARGET_SIZE = TARGET_H * TARGET_W  # 5,242,880
MAX_RANGE = 5.0


class ScanCompressionRelay(Node):
    def __init__(self, encoder_path, decoder_path, downsample_factor, device):
        super().__init__('scan_compression_relay')
        self.device = device
        self.max_range = MAX_RANGE
        self.scan_count = 0
        self.total_latency_ms = 0.0

        # Load models
        self.get_logger().info(f'Loading models on {device}...')
        self.enc = Encoder(1, 1, downsample_factor).to(device).eval()
        self.dec = Decoder(1, 1, 32).to(device).eval()
        self.enc.load_state_dict(torch.load(encoder_path, map_location=device,
                                             weights_only=True))
        self.dec.load_state_dict(torch.load(decoder_path, map_location=device,
                                             weights_only=True))

        # Warmup GPU
        self.get_logger().info('Warming up GPU...')
        dummy = torch.randn(1, 1, TARGET_H, TARGET_W, device=device)
        with torch.no_grad():
            for _ in range(5):
                z = self.enc(dummy)
                _ = self.dec(z, target_h=TARGET_H, target_w=TARGET_W)
        if device == 'cuda':
            torch.cuda.synchronize()
        self.get_logger().info('GPU warm, ready.')

        # Publisher: reconstructed scan
        self.pub = self.create_publisher(
            LaserScan, '/robot1/scan_decoded',
            rclpy.qos.QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                depth=10))

        # Subscriber: original scan (BEST_EFFORT to reduce overhead)
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)
        self.create_subscription(LaserScan, '/robot1/scan', self.cb, qos_sub)
        self.get_logger().info('Relay active: /robot1/scan → encode → decode → /robot1/scan_decoded')

    def cb(self, msg):
        t0 = time.perf_counter()

        # Get ranges, pad to TARGET_SIZE if needed
        ranges = np.array(msg.ranges, dtype=np.float32)
        n = len(ranges)
        if n < TARGET_SIZE:
            ranges = np.concatenate([ranges, np.zeros(TARGET_SIZE - n, dtype=np.float32)])
        elif n > TARGET_SIZE:
            ranges = ranges[:TARGET_SIZE]

        # Normalize and reshape to (1, 1, 4096, 1280)
        ranges_norm = np.clip(ranges, 0.0, self.max_range) / self.max_range
        x = torch.from_numpy(ranges_norm.reshape(1, 1, TARGET_H, TARGET_W)).to(self.device)

        # Encode → Decode
        with torch.no_grad():
            z = self.enc(x)
            xhat = self.dec(z, target_h=TARGET_H, target_w=TARGET_W)

        # Denormalize and flatten
        decoded = xhat.squeeze().cpu().numpy() * self.max_range
        decoded_flat = decoded.ravel()[:n].astype(np.float32)  # trim padding

        # Build output message (copy all metadata from original)
        # Assign numpy array directly — rclpy handles it without Python list conversion
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = array.array('f', decoded_flat.tobytes())
        out.intensities = []  # empty, same as plugin

        self.pub.publish(out)

        dt_ms = (time.perf_counter() - t0) * 1000
        self.scan_count += 1
        self.total_latency_ms += dt_ms
        if self.scan_count % 10 == 0:
            avg = self.total_latency_ms / self.scan_count
            self.get_logger().info(
                f'Scan {self.scan_count}: relay latency {dt_ms:.1f} ms wall '
                f'(avg {avg:.1f} ms), latent {tuple(z.shape)}')


def main():
    encoder_path = '/home/ubuntu/workspace/models_scan_enc.pth'
    decoder_path = '/home/ubuntu/workspace/models_scan_dec.pth'
    downsample_factor = 8
    device = 'cuda' if torch.cuda.is_available() else 'cpu'

    for i, arg in enumerate(sys.argv):
        if arg == '--encoder' and i + 1 < len(sys.argv):
            encoder_path = sys.argv[i + 1]
        if arg == '--decoder' and i + 1 < len(sys.argv):
            decoder_path = sys.argv[i + 1]
        if arg == '--downsample-factor' and i + 1 < len(sys.argv):
            downsample_factor = int(sys.argv[i + 1])
        if arg == '--cpu':
            device = 'cpu'

    rclpy.init()
    node = ScanCompressionRelay(encoder_path, decoder_path, downsample_factor, device)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
