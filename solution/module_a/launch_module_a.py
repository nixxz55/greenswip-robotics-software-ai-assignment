#!/usr/bin/env python3
"""Launch file for Module A: fixed mock sensors + robot_localization EKF."""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    module_dir = os.path.dirname(os.path.abspath(__file__))
    sensor_script = os.path.join(module_dir, 'mock_sensors_fixed.py')
    ekf_config = os.path.join(module_dir, 'ekf_fixed.yaml')

    mock_sensors_proc = ExecuteProcess(
        cmd=['python3', sensor_script],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config],
    )

    return LaunchDescription([
        mock_sensors_proc,
        ekf_node,
    ])
