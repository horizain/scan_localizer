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

"""Production launch file for scan_localizer (no simulator node)."""

import launch
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for production or Nav2 lifecycle deployment."""
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    params_file = LaunchConfiguration('params_file')

    default_params = PathJoinSubstitution([
        FindPackageShare('scan_localizer'), 'config', 'localizer.yaml'
    ])

    declare_args = [
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Top-level ROS 2 namespace for scan_localizer'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation / rosbag clock if true'),
        DeclareLaunchArgument(
            'autostart', default_value='false',
            description='Auto configure+activate node (false for Nav2 lifecycle_manager)'),
        DeclareLaunchArgument(
            'use_composition', default_value='true',
            description='Run inside component_container_mt with intra-process comms'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Path to scan_localizer YAML parameter file'),
    ]

    runtime_overrides = {
        'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        'autostart': ParameterValue(autostart, value_type=bool),
    }

    composable_localizer = ComposableNode(
        package='scan_localizer',
        plugin='sloc::LocalizerNode',
        name='scan_localizer',
        namespace=namespace,
        parameters=[params_file, runtime_overrides],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    container = ComposableNodeContainer(
        name='localization_container',
        namespace=namespace,
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[composable_localizer],
        output='screen',
        condition=IfCondition(use_composition),
    )

    standalone_localizer = Node(
        package='scan_localizer',
        executable='scan_localizer_node',
        name='scan_localizer',
        namespace=namespace,
        parameters=[params_file, runtime_overrides],
        output='screen',
        condition=UnlessCondition(use_composition),
    )

    return launch.LaunchDescription(
        declare_args + [container, standalone_localizer]
    )
