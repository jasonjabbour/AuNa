#!/usr/bin/env python3
"""Subscriber: measures latency from embedded timestamp. Run in a DIFFERENT container."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray
import time, sys, statistics

class Sub(Node):
    def __init__(self, target=200):
        super().__init__('latency_sub')
        self.sub = self.create_subscription(UInt8MultiArray, '/latency_test', self.cb, 10)
        self.delays = []
        self.target = target
    def cb(self, msg):
        recv = time.monotonic_ns()
        send = int.from_bytes(bytes(msg.data[:8]), 'little')
        d = (recv - send) / 1000.0
        if d > 0:
            self.delays.append(d)
        if len(self.delays) >= self.target:
            data = self.delays[10:]  # skip warmup
            print(f"n={len(data)} | "
                  f"mean={statistics.mean(data):.1f} µs | "
                  f"median={statistics.median(data):.1f} µs | "
                  f"p95={sorted(data)[int(len(data)*0.95)]:.1f} µs | "
                  f"stdev={statistics.stdev(data):.1f} µs")
            raise SystemExit(0)

rclpy.init()
node = Sub()
rclpy.spin(node)
