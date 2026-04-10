#!/usr/bin/env python3
"""
Non-interactive LTTng tracing launcher for ROS2 middleware overhead measurement.

Starts an LTTng session, records for a given duration, then stops.
Trace output (CTF format) goes to <base_path>/<session_name>/.

Usage:
    python3 trace_middleware.py --duration 30 --path /home/ubuntu/workspace/traces
"""

import argparse
import sys
import time

from tracetools_trace.tools.lttng import lttng_init, lttng_fini


EVENTS_UST = [
    'ros2:rcl_init',
    'ros2:rcl_node_init',
    'ros2:rmw_publisher_init',
    'ros2:rcl_publisher_init',
    'ros2:rclcpp_publish',
    'ros2:rcl_publish',
    'ros2:rmw_publish',
    'ros2:rmw_subscription_init',
    'ros2:rcl_subscription_init',
    'ros2:rclcpp_subscription_init',
    'ros2:rclcpp_subscription_callback_added',
    'ros2:rmw_take',
    'ros2:rcl_take',
    'ros2:rclcpp_take',
    'ros2:rcl_timer_init',
    'ros2:rclcpp_timer_callback_added',
    'ros2:rclcpp_timer_link_node',
    'ros2:rclcpp_callback_register',
    'ros2:callback_start',
    'ros2:callback_end',
]

CONTEXT_FIELDS = ['procname', 'vpid', 'vtid']


def main():
    parser = argparse.ArgumentParser(description='ROS2 middleware tracing')
    parser.add_argument('--duration', type=int, default=30,
                        help='Trace duration in seconds (default: 30)')
    parser.add_argument('--path', type=str,
                        default='/home/ubuntu/workspace/traces',
                        help='Base path for trace output')
    parser.add_argument('--session-name', type=str,
                        default='middleware_overhead',
                        help='LTTng session name')
    args = parser.parse_args()

    print(f'Starting LTTng trace session: {args.session_name}')
    print(f'Duration: {args.duration}s')
    print(f'Output: {args.path}/{args.session_name}/')
    print(f'Events: {len(EVENTS_UST)} UST tracepoints')

    trace_dir = lttng_init(
        session_name=args.session_name,
        base_path=args.path,
        ros_events=EVENTS_UST,
        kernel_events=[],
        context_fields=CONTEXT_FIELDS,
    )

    if trace_dir is None:
        print('ERROR: Failed to initialize LTTng session', file=sys.stderr)
        sys.exit(1)

    print(f'Trace directory: {trace_dir}')
    print(f'Recording for {args.duration} seconds...')

    try:
        time.sleep(args.duration)
    except KeyboardInterrupt:
        print('\nInterrupted, stopping trace...')

    lttng_fini(session_name=args.session_name)
    print(f'Trace complete. Data written to: {trace_dir}')
    print(f'Analyze with: python3 analyze_trace.py --trace-dir {trace_dir}')


if __name__ == '__main__':
    main()
