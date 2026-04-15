#!/usr/bin/env python3
"""
Command velocity multiplexer (Python port of cmd_vel_multiplexer_node.cpp).

Subscribes to multiple input sources (wallfollowing, teleop, cacc, nav2),
forwards the active source to three output topics simultaneously.

Usage:
  python3 cmd_multiplexer_node.py
  # env vars: ROBOT_INDEX, INITIAL_SOURCE
"""

import os
import time

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, TwistStamped
from ackermann_msgs.msg import AckermannDriveStamped

# Config file path (inside container)
TOPICS_FILE = os.environ.get(
    'TOPICS_FILE',
    '/home/ubuntu/workspace/auna_common/config/control/topics.yaml')

# Fallback if running outside container
TOPICS_FILE_LOCAL = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'auna_common', 'config', 'control', 'topics.yaml')

PUBLISH_RATE = 100.0  # Hz keepalive timer


class CmdVelMultiplexer(Node):
    def __init__(self):
        super().__init__('cmd_vel_multiplexer')

        robot_index = int(os.environ.get('ROBOT_INDEX', '1'))
        ns = f'/robot{robot_index}'
        self.current_source = os.environ.get('INITIAL_SOURCE', 'wallfollowing')

        # Load topics config
        topics_file = TOPICS_FILE if os.path.exists(TOPICS_FILE) else TOPICS_FILE_LOCAL
        with open(topics_file) as f:
            config = yaml.safe_load(f)

        node_config = config.get('cmd_vel_multiplexer_node', config)
        inputs = node_config.get('inputs', [])
        outputs = node_config.get('outputs', [])

        # Message type mapping
        self.msg_types = {
            'Twist': Twist,
            'TwistStamped': TwistStamped,
            'AckermannDriveStamped': AckermannDriveStamped,
        }

        # Internal state: latest AckermannDriveStamped per source
        self.last_msgs = {}

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Create subscribers for each input source
        for inp in inputs:
            name = inp['name']
            topic = f'{ns}/{inp["topic"]}'
            msg_type = self.msg_types[inp['type']]
            self.last_msgs[name] = None

            # Bind source name into callback
            self.create_subscription(
                msg_type, topic,
                lambda msg, src=name, typ=inp['type']: self._input_cb(msg, src, typ),
                qos)
            self.get_logger().info(f'  input: {name} [{inp["type"]}] <- {topic}')

        # Create publishers for each output topic
        self.output_pubs = {}
        for out in outputs:
            topic = f'{ns}/{out["topic"]}'
            msg_type = self.msg_types[out['type']]
            self.output_pubs[out['name']] = {
                'pub': self.create_publisher(msg_type, topic, qos),
                'type': out['type'],
            }
            self.get_logger().info(f'  output: {out["name"]} [{out["type"]}] -> {topic}')

        # Keepalive timer
        self.create_timer(1.0 / PUBLISH_RATE, self._publish)

        self.get_logger().info(
            f'CmdVelMultiplexer: active_source={self.current_source}  ns={ns}')

    def _input_cb(self, msg, source_name: str, msg_type: str):
        """Convert any input message to AckermannDriveStamped and store."""
        t_recv = time.monotonic_ns()
        ack = AckermannDriveStamped()

        if msg_type == 'AckermannDriveStamped':
            ack = msg
            t_upstream = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            transport_us = (t_recv - t_upstream) // 1000
            self.get_logger().info(
                f'[PROFILE] node=mux transport_us={transport_us}',
                throttle_duration_sec=2.0)
        elif msg_type == 'TwistStamped':
            ack.header = msg.header
            ack.drive.speed = msg.twist.linear.x
            ack.drive.steering_angle = msg.twist.angular.z
        elif msg_type == 'Twist':
            ack.drive.speed = msg.linear.x
            ack.drive.steering_angle = msg.angular.z

        self.last_msgs[source_name] = ack

        # Event-driven: publish immediately if active source
        if source_name == self.current_source:
            self._publish()

    def _publish(self):
        """Publish current active source message to all outputs."""
        ack = self.last_msgs.get(self.current_source)
        if ack is None:
            # No message from active source yet — publish zeros
            ack = AckermannDriveStamped()

        for name, out in self.output_pubs.items():
            if out['type'] == 'AckermannDriveStamped':
                out['pub'].publish(ack)
            elif out['type'] == 'TwistStamped':
                ts = TwistStamped()
                ts.header = ack.header
                ts.twist.linear.x = ack.drive.speed
                ts.twist.angular.z = ack.drive.steering_angle
                out['pub'].publish(ts)
            elif out['type'] == 'Twist':
                tw = Twist()
                tw.linear.x = ack.drive.speed
                tw.angular.z = ack.drive.steering_angle
                out['pub'].publish(tw)


def main():
    rclpy.init()
    node = CmdVelMultiplexer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
