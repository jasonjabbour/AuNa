#!/usr/bin/env python3
"""
Measure Gazebo physics stall duration caused by ray-casting.

Subscribes to /gazebo/<world>/diagnostics via gz topic, records wall-clock
time of each physics step, identifies stalls (gaps > threshold), and reports
statistics.

Usage (run inside gazebo container):
    python3 measure_stall.py --duration 10 --world racetrack
"""

import argparse
import subprocess
import time
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=10,
                        help='Measurement duration in wall-clock seconds')
    parser.add_argument('--world', type=str, default='racetrack',
                        help='Gazebo world name')
    parser.add_argument('--stall-threshold-ms', type=float, default=30,
                        help='Min gap (ms) to count as a stall')
    args = parser.parse_args()

    topic = '/gazebo/%s/diagnostics' % args.world
    proc = subprocess.Popen(
        ['gz', 'topic', '-e', topic],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )

    wall_times = []
    start = time.monotonic()
    while time.monotonic() - start < args.duration:
        line = proc.stdout.readline()
        if not line:
            break
        if 'real_time_factor' in line:
            wall_times.append(time.monotonic())

    proc.kill()
    proc.wait()

    if len(wall_times) < 10:
        print('ERROR: Too few samples (%d). Is Gazebo running?' % len(wall_times),
              file=sys.stderr)
        sys.exit(1)

    deltas_ms = [(wall_times[i] - wall_times[i - 1]) * 1000
                 for i in range(1, len(wall_times))]

    threshold = args.stall_threshold_ms
    stalls = [d for d in deltas_ms if d >= threshold]
    non_stalls = [d for d in deltas_ms if d < threshold]

    total_wall = (wall_times[-1] - wall_times[0]) * 1000
    total_stall = sum(stalls)
    num_steps = len(deltas_ms)

    if stalls:
        mean_stall = sum(stalls) / len(stalls)
        min_stall = min(stalls)
        max_stall = max(stalls)
    else:
        mean_stall = min_stall = max_stall = 0.0

    # Output as key=value for easy parsing
    print('total_steps=%d' % num_steps)
    print('total_wall_ms=%.1f' % total_wall)
    print('num_stalls=%d' % len(stalls))
    print('mean_stall_ms=%.1f' % mean_stall)
    print('min_stall_ms=%.1f' % min_stall)
    print('max_stall_ms=%.1f' % max_stall)
    print('total_stall_ms=%.1f' % total_stall)
    print('stall_pct=%.1f' % (total_stall / total_wall * 100 if total_wall > 0 else 0))
    print('physics_running_ms=%.1f' % (total_wall - total_stall))


if __name__ == '__main__':
    main()
