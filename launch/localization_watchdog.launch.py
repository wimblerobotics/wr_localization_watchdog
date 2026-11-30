# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Start the localization watchdog.

Launch arguments:
    params_file: YAML with the watchdog's parameters (default: the package's
        config/localization_watchdog.yaml; copy and edit it for your robot).
    use_sim_time: use the /clock topic (true in simulation).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    share = Path(get_package_share_directory('wr_localization_watchdog'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(share / 'config' / 'localization_watchdog.yaml'),
            description='Watchdog parameters'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use simulation time'),
        Node(
            package='wr_localization_watchdog',
            executable='localization_watchdog',
            name='localization_watchdog',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                value_type=bool)},
            ],
        ),
    ])
