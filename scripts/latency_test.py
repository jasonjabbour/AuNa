#!/usr/bin/env python3
"""
Two-node latency test: publisher sends large byte arrays, subscriber measures round-trip.
Runs publisher and subscriber in separate threads (simulating separate processes).
Uses std_msgs/UInt8MultiArray to control exact payload size.
"""
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import UInt8MultiArray
import time
import threading
import sys
import statistics

class Publisher(Node):
    def __init__(self, size_bytes, rate_hz=20):
        super().__init__('latency_pub')
        self.pub = self.create_publisher(UInt8MultiArray, '/latency_test', 10)
        self.size = size_bytes
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)
        self.seq = 0

    def tick(self):
        msg = UInt8MultiArray()
        # First 8 bytes = wall timestamp (nanoseconds), rest = padding
        ts = time.monotonic_ns()
        ts_bytes = ts.to_bytes(8, 'little')
        msg.data = list(ts_bytes) + [0] * (self.size - 8)
        self.pub.publish(msg)
        self.seq += 1


class Subscriber(Node):
    def __init__(self, num_samples=100):
        super().__init__('latency_sub')
        self.sub = self.create_subscription(UInt8MultiArray, '/latency_test', self.cb, 10)
        self.delays = []
        self.target = num_samples

    def cb(self, msg):
        recv_ts = time.monotonic_ns()
        send_ts = int.from_bytes(bytes(msg.data[:8]), 'little')
        delay_us = (recv_ts - send_ts) / 1000.0
        if delay_us > 0:
            self.delays.append(delay_us)

    @property
    def done(self):
        return len(self.delays) >= self.target


def run_test(size_bytes, num_samples=200):
    rclpy.init()

    pub = Publisher(size_bytes)
    sub = Subscriber(num_samples)

    pub_exec = SingleThreadedExecutor()
    sub_exec = SingleThreadedExecutor()
    pub_exec.add_node(pub)
    sub_exec.add_node(sub)

    def spin_pub():
        while rclpy.ok() and not sub.done:
            pub_exec.spin_once(timeout_sec=0.05)

    def spin_sub():
        while rclpy.ok() and not sub.done:
            sub_exec.spin_once(timeout_sec=0.05)

    t1 = threading.Thread(target=spin_pub)
    t2 = threading.Thread(target=spin_sub)
    t1.start()
    t2.start()
    t1.join(timeout=30)
    t2.join(timeout=30)

    # Skip first 10 warmup
    delays = sub.delays[10:]
    if delays:
        size_kb = size_bytes / 1024
        print(f"{size_kb:>8.0f} KB | "
              f"mean={statistics.mean(delays):>8.1f} µs | "
              f"median={statistics.median(delays):>8.1f} µs | "
              f"p95={sorted(delays)[int(len(delays)*0.95)]:>8.1f} µs | "
              f"n={len(delays)}")
    else:
        print(f"  No data for {size_bytes} bytes")

    pub.destroy_node()
    sub.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    size_kb = int(sys.argv[1]) if len(sys.argv) > 1 else 1024
    run_test(size_kb * 1024)
