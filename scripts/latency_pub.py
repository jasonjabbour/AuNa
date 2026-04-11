#!/usr/bin/env python3
"""Publisher: sends UInt8MultiArray with timestamp embedded. Run in one container."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray
import time, sys

class Pub(Node):
    def __init__(self, size_bytes):
        super().__init__('latency_pub')
        self.pub = self.create_publisher(UInt8MultiArray, '/latency_test', 10)
        self.size = size_bytes
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz
    def tick(self):
        msg = UInt8MultiArray()
        ts = time.monotonic_ns()
        ts_bytes = list(ts.to_bytes(8, 'little'))
        msg.data = ts_bytes + [0] * (self.size - 8)
        self.pub.publish(msg)

rclpy.init()
size = int(sys.argv[1]) * 1024 if len(sys.argv) > 1 else 8192
node = Pub(size)
print(f"Publishing {size/1024:.0f} KB at 20 Hz")
rclpy.spin(node)
