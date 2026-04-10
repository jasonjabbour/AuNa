#!/usr/bin/env python3
"""
Analyze LTTng/ros2_tracing CTF data to compute ROS2 middleware overhead.

Reads trace events, matches publish→callback pairs per topic, and outputs:
  - mean_transport_time_us: rmw_publish → callback_end (per topic)
  - mean_computation_time_us: callback_start → callback_end (per topic)
  - mean_msg_size_bytes: estimated from message type

Usage:
    python3 analyze_trace.py --trace-dir /path/to/traces/middleware_overhead
    python3 analyze_trace.py --trace-dir /path/to/traces/middleware_overhead --output middleware_overhead.csv
"""

import argparse
import csv
import os
import sys
from collections import defaultdict

import babeltrace


# Estimated message sizes (CDR serialized)
# These are computed from the message definitions
MSG_SIZE_ESTIMATES = {
    # LaserScan with 100000 samples: header(~20) + 7*float32(28) + ranges(400000) + intensities(400000)
    'sensor_msgs/msg/LaserScan': None,  # computed dynamically from samples param
    # AckermannDriveStamped: header(~20) + drive(5*float32=20) + padding
    'ackermann_msgs/msg/AckermannDriveStamped': 56,
    # TwistStamped: header(~20) + twist(6*float32=24) + padding
    'geometry_msgs/msg/TwistStamped': 56,
    # Twist: 6*float32 = 48
    'geometry_msgs/msg/Twist': 48,
}


def compute_scan_size(num_samples):
    """Estimate CDR serialized size of LaserScan with given samples."""
    header = 20  # stamp(8) + frame_id string(~12)
    scalars = 7 * 4  # 7 float32 fields
    ranges = num_samples * 4
    intensities = num_samples * 4
    return header + scalars + ranges + intensities


def main():
    parser = argparse.ArgumentParser(
        description='Analyze ROS2 tracing data for middleware overhead')
    parser.add_argument('--trace-dir', required=True,
                        help='Path to CTF trace directory')
    parser.add_argument('--output', default='middleware_overhead.csv',
                        help='Output CSV file path (default: middleware_overhead.csv)')
    parser.add_argument('--scan-samples', type=int, default=100000,
                        help='Number of LIDAR samples (for size estimate)')
    args = parser.parse_args()

    if not os.path.isdir(args.trace_dir):
        print(f'ERROR: Trace directory not found: {args.trace_dir}',
              file=sys.stderr)
        sys.exit(1)

    tc = babeltrace.TraceCollection()
    handle = tc.add_traces_recursive(args.trace_dir, 'ctf')
    if handle is None:
        print(f'ERROR: Could not open traces in {args.trace_dir}',
              file=sys.stderr)
        sys.exit(1)

    # Phase 1: Build mappings from init events
    # publisher_handle → topic_name
    pub_topics = {}
    # subscription_handle (rcl level) → topic_name
    sub_topics = {}
    # rclcpp subscription pointer → rcl subscription_handle
    rclcpp_sub_to_rcl = {}
    # callback_handle → rclcpp subscription pointer
    callback_to_sub = {}
    # callback_handle → callback symbol (for identification)
    callback_symbols = {}
    # node_handle → node_name
    node_names = {}

    # Phase 2 data: timed events
    # topic → list of rmw_publish timestamps
    publish_times = defaultdict(list)
    # callback_handle → list of (start_ns, end_ns)
    callback_intervals = {}
    # Temporary: track in-flight callback_start events
    callback_starts = {}

    print(f'Reading trace data from: {args.trace_dir}')
    event_count = 0

    for event in tc.events:
        event_count += 1
        name = event.name
        ts = event.timestamp  # nanoseconds

        # --- Init events (build mappings) ---
        if name == 'ros2:rcl_publisher_init':
            pub_handle = event['publisher_handle']
            topic = event['topic_name']
            pub_topics[pub_handle] = topic

        elif name == 'ros2:rcl_subscription_init':
            sub_handle = event['subscription_handle']
            topic = event['topic_name']
            sub_topics[sub_handle] = topic

        elif name == 'ros2:rclcpp_subscription_init':
            rcl_handle = event['subscription_handle']
            rclcpp_handle = event['subscription']
            rclcpp_sub_to_rcl[rclcpp_handle] = rcl_handle

        elif name == 'ros2:rclcpp_subscription_callback_added':
            rclcpp_handle = event['subscription']
            cb_handle = event['callback']
            callback_to_sub[cb_handle] = rclcpp_handle

        elif name == 'ros2:rclcpp_timer_callback_added':
            # Track timer callbacks too (multiplexer uses a timer)
            timer_handle = event['timer_handle']
            cb_handle = event['callback']
            # Mark as timer callback (no subscription)
            callback_to_sub[cb_handle] = f'timer:{timer_handle}'

        elif name == 'ros2:rclcpp_callback_register':
            cb_handle = event['callback']
            symbol = event['symbol']
            callback_symbols[cb_handle] = symbol

        elif name == 'ros2:rcl_node_init':
            node_handle = event['node_handle']
            try:
                node_name = event['node_name']
                namespace = event['namespace']
                node_names[node_handle] = f'{namespace}/{node_name}'
            except KeyError:
                pass

        # --- Timed events ---
        elif name == 'ros2:rcl_publish':
            pub_handle = event['publisher_handle']
            topic = pub_topics.get(pub_handle)
            if topic:
                publish_times[topic].append(ts)

        elif name == 'ros2:callback_start':
            cb_handle = event['callback']
            callback_starts[cb_handle] = ts

        elif name == 'ros2:callback_end':
            cb_handle = event['callback']
            start_ts = callback_starts.pop(cb_handle, None)
            if start_ts is not None:
                if cb_handle not in callback_intervals:
                    callback_intervals[cb_handle] = []
                callback_intervals[cb_handle].append((start_ts, ts))

    print(f'Processed {event_count} trace events')
    print(f'Publishers: {len(pub_topics)}')
    print(f'Subscriptions: {len(sub_topics)}')
    print(f'Callbacks: {len(callback_symbols)}')

    # Phase 3: Compute per-topic metrics
    # For each subscription callback, find the matching publisher topic
    # and compute transport time = callback_start - most_recent_publish

    # Build: topic → list of callback (start, end) pairs
    # Chain: callback → rclcpp_sub → rcl_sub → topic
    topic_callbacks = defaultdict(list)
    for cb_handle, intervals in callback_intervals.items():
        rclcpp_handle = callback_to_sub.get(cb_handle)
        if rclcpp_handle and not str(rclcpp_handle).startswith('timer:'):
            rcl_handle = rclcpp_sub_to_rcl.get(rclcpp_handle)
            if rcl_handle:
                topic = sub_topics.get(rcl_handle)
                if topic:
                    topic_callbacks[topic].extend(intervals)

    # For each topic, match publish → callback_end
    results = {}
    for topic in sorted(topic_callbacks.keys()):
        pub_ts_list = sorted(publish_times.get(topic, []))
        cb_list = sorted(topic_callbacks[topic], key=lambda x: x[0])

        if not pub_ts_list or not cb_list:
            continue

        transport_times = []
        computation_times = []

        pub_idx = 0
        for cb_start, cb_end in cb_list:
            # Find the most recent publish before this callback_start
            while (pub_idx < len(pub_ts_list) - 1
                   and pub_ts_list[pub_idx + 1] <= cb_start):
                pub_idx += 1

            if pub_idx < len(pub_ts_list) and pub_ts_list[pub_idx] <= cb_start:
                # transport = publish → callback_end
                transport_ns = cb_end - pub_ts_list[pub_idx]
                # sanity check: should be positive and < 1 second
                if 0 < transport_ns < 1_000_000_000:
                    transport_times.append(transport_ns)

            # computation = callback_start → callback_end
            comp_ns = cb_end - cb_start
            if 0 < comp_ns < 1_000_000_000:
                computation_times.append(comp_ns)

        if transport_times and computation_times:
            mean_transport_us = sum(transport_times) / len(transport_times) / 1000
            mean_computation_us = (sum(computation_times)
                                   / len(computation_times) / 1000)

            # Estimate message size
            if 'scan' in topic:
                msg_size = compute_scan_size(args.scan_samples)
            elif 'cmd_vel' in topic:
                msg_size = MSG_SIZE_ESTIMATES.get(
                    'ackermann_msgs/msg/AckermannDriveStamped', 56)
            else:
                msg_size = 0

            results[topic] = {
                'topic': topic,
                'mean_transport_time_us': round(mean_transport_us, 1),
                'mean_computation_time_us': round(mean_computation_us, 1),
                'mean_msg_size_bytes': msg_size,
            }

    # Phase 4: Write CSV
    if not results:
        print('WARNING: No matching publish→callback pairs found.')
        print('Make sure the traced nodes are running and publishing.')
        sys.exit(1)

    with open(args.output, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=[
            'topic', 'mean_transport_time_us',
            'mean_computation_time_us', 'mean_msg_size_bytes'])
        writer.writeheader()
        for topic in sorted(results.keys()):
            writer.writerow(results[topic])

    print(f'\nResults written to: {args.output}')
    print()
    print(f'{"topic":<45} {"transport_us":>14} {"compute_us":>12} {"msg_bytes":>12}')
    print('-' * 85)
    for topic in sorted(results.keys()):
        r = results[topic]
        print(f'{r["topic"]:<45} {r["mean_transport_time_us"]:>14.1f} '
              f'{r["mean_computation_time_us"]:>12.1f} '
              f'{r["mean_msg_size_bytes"]:>12}')


if __name__ == '__main__':
    main()
