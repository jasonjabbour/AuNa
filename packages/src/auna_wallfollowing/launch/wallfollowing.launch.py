# Copyright 2025 Harun Teper
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


import os
from launch_ros.actions import Node, PushRosNamespace
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_context import LaunchContext


def include_launch_description(context: LaunchContext):
    """Return launch description."""
    launch_description_content = []

    # Get robot_index and construct namespace
    robot_index = int(os.environ.get('ROBOT_INDEX', '0'))
    namespace = f"robot{robot_index}"

    # auna_common paths
    auna_common_path = "/home/ubuntu/workspace/auna_common"
    controller_type = os.environ.get('CONTROLLER_TYPE', 'wallfollowing')
    car_model = os.environ.get('CAR_MODEL', 'race_car')

    if controller_type == 'follow_the_gap':
        config_file = os.path.join(
            auna_common_path, 'config', 'wallfollowing', 'follow_the_gap.yaml')
        # SCAN_TOPIC env var overrides the lidarscan_topic parameter from YAML.
        # Set SCAN_TOPIC=scan_decoded when running with compression pipeline;
        # leave unset for baseline (uses YAML default: "scan").
        params = [config_file]
        scan_topic = os.environ.get('SCAN_TOPIC', '')
        if scan_topic:
            params.append({'lidarscan_topic': scan_topic})
        node = Node(
            package='auna_wallfollowing',
            executable='follow_the_gap_node',
            name='follow_the_gap',
            output='screen',
            parameters=params,
        )
    else:
        config_suffix = '_autocar' if car_model == 'autocar' else ''
        config_file = os.path.join(
            auna_common_path, 'config', 'wallfollowing',
            f'wallfollowing{config_suffix}.yaml')
        node = Node(
            package='auna_wallfollowing',
            executable='wallfollowing_node',
            name='wallfollowing_node',
            output='screen',
            parameters=[config_file],
        )

    push_ns = PushRosNamespace(namespace)
    launch_description_content.append(push_ns)
    launch_description_content.append(node)

    return launch_description_content


def generate_launch_description():
    """Return launch description."""
    # Launch Description
    launch_description = LaunchDescription()

    launch_description.add_action(OpaqueFunction(
        function=include_launch_description))

    return launch_description
