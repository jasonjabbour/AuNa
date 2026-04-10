#!/usr/bin/env python3
"""
Measure one lap: time, collisions, and XY path.
Uses /model_states for ground-truth position/velocity.

Output: JSON to stdout + path CSV to --path-file.
Usage: python3 measure_lap.py --timeout 200 --path-file /path/to/path.csv
"""

import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates
import math
import sys
import json
import time
import csv


class LapMeasurer(Node):
    def __init__(self):
        super().__init__('lap_measurer')
        self.create_subscription(ModelStates, '/model_states', self.cb, 10)

        self.start_pos = None
        self.prev_pos = None
        self.total_distance = 0.0
        self.collisions = 0
        self.in_stall = False
        self.stall_start = 0.0

        self.started = False
        self.start_wall = 0.0
        self.lap_completed = False
        self.lap_time = None

        self.path = []  # list of (time_s, x, y)

    def cb(self, msg):
        try:
            idx = msg.name.index('robot1')
        except ValueError:
            return

        p = msg.pose[idx].position
        v = msg.twist[idx].linear
        speed = math.sqrt(v.x ** 2 + v.y ** 2)
        x, y = p.x, p.y
        now = time.monotonic()

        if self.start_pos is None:
            self.start_pos = (x, y)
            self.prev_pos = (x, y)
            return

        if not self.started:
            if speed > 0.3:
                self.started = True
                self.start_wall = now
                self.start_pos = (x, y)
                self.prev_pos = (x, y)
                self.total_distance = 0.0
            return

        # Record path
        t = round(now - self.start_wall, 3)
        self.path.append((t, round(x, 4), round(y, 4)))

        # Track distance
        dx = x - self.prev_pos[0]
        dy = y - self.prev_pos[1]
        step = math.sqrt(dx * dx + dy * dy)
        if step < 2.0:
            self.total_distance += step
        self.prev_pos = (x, y)

        # Collision: speed < 0.05 for > 0.5s
        if speed < 0.05:
            if not self.in_stall:
                self.in_stall = True
                self.stall_start = now
            elif (now - self.stall_start) > 0.5:
                self.collisions += 1
                self.in_stall = False
        else:
            self.in_stall = False

        # Lap: return within 2m of start after > 20m
        if not self.lap_completed and self.total_distance > 20.0:
            d = math.sqrt((x - self.start_pos[0]) ** 2 +
                          (y - self.start_pos[1]) ** 2)
            if d < 2.0:
                self.lap_completed = True
                self.lap_time = round(now - self.start_wall, 2)


def main():
    timeout = 200.0
    path_file = None
    for i, arg in enumerate(sys.argv):
        if arg == '--timeout' and i + 1 < len(sys.argv):
            timeout = float(sys.argv[i + 1])
        if arg == '--path-file' and i + 1 < len(sys.argv):
            path_file = sys.argv[i + 1]

    rclpy.init()
    node = LapMeasurer()

    t0 = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.lap_completed or (time.monotonic() - t0) > timeout:
                break
    except Exception:
        pass

    # Save path CSV
    if path_file and node.path:
        with open(path_file, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time_s', 'x', 'y'])
            w.writerows(node.path)

    result = {
        'lap_completed': node.lap_completed,
        'lap_time_s': node.lap_time,
        'collisions': node.collisions,
        'total_distance_m': round(node.total_distance, 2),
    }
    print(json.dumps(result))

    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
