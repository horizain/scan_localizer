# Copyright 2026 ruijianding
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""End-to-end simulation mapping demo: scan_localizer_sim + MapperNode."""

import launch
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch simulated warehouse robot with live 2D SLAM mapping."""
    use_composition = LaunchConfiguration('use_composition')
    use_imu = LaunchConfiguration('use_imu')
    params_file = LaunchConfiguration('params_file')
    save_map_path = LaunchConfiguration('save_map_path')

    default_params = PathJoinSubstitution([
        FindPackageShare('scan_localizer'), 'config', 'mapper.yaml'
    ])

    declare_args = [
        DeclareLaunchArgument(
            'use_composition', default_value='true',
            description='Run MapperNode inside component_container_mt'),
        DeclareLaunchArgument(
            'use_imu', default_value='true',
            description='Enable IMU gyro heading fusion and online bias estimation'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Mapper YAML parameter file path'),
        DeclareLaunchArgument(
            'save_map_path', default_value='/tmp/scan_mapper_demo_map',
            description='Default output path prefix for /mapper/save_map service'),
    ]

    demo_overrides = {
        'autostart': True,
        'use_imu': use_imu,
        'save_map_path': save_map_path,
        'map_publish_period_s': 1.0,
    }

    sim = Node(
        package='scan_localizer',
        executable='scan_localizer_sim',
        name='scan_localizer_sim',
        output='screen',
    )

    composable_mapper = ComposableNode(
        package='scan_localizer',
        plugin='sloc::MapperNode',
        name='scan_mapper',
        namespace='',
        parameters=[params_file, demo_overrides],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    container = ComposableNodeContainer(
        name='mapping_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[composable_mapper],
        output='screen',
        condition=IfCondition(use_composition),
    )

    standalone_mapper = Node(
        package='scan_localizer',
        executable='scan_mapper_node',
        name='scan_mapper',
        namespace='',
        parameters=[params_file, demo_overrides],
        output='screen',
        condition=UnlessCondition(use_composition),
    )

    return launch.LaunchDescription(
        declare_args + [sim, container, standalone_mapper]
    )
