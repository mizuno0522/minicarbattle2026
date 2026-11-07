#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ハードウェア層 (Arduino ブリッジ + カメラ) の起動。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('minicar_hw')
    params = os.path.join(pkg, 'config', 'hw_params.yaml')

    use_camera = LaunchConfiguration('use_camera')
    use_arduino = LaunchConfiguration('use_arduino')
    serial_port = LaunchConfiguration('serial_port')

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='カメラを積んでいないなら false (camera_node を起動しない)'),
        DeclareLaunchArgument('use_arduino', default_value='true'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('rpm_model', default_value='false',
                              description='RPM を使わずスロットルから車輪速を見積もる (センサ不良時の縮退)'),
        DeclareLaunchArgument('rpm_model_kind', default_value='lag', description='見積もりの式: lag (2026-10-10〜の一次遅れ) / esc (2026-10-12 の録画から取り出した車の式)'),
        DeclareLaunchArgument('rpm_model_esc_gain', default_value='0.0'),
        DeclareLaunchArgument('rpm_model_fwd_offset', default_value='0.045'),
        DeclareLaunchArgument('rpm_model_max_throttle', default_value='0.38',
                              description='RPM なしのときのスロットル上限 (race.launch は v_max から出す)'),

        Node(
            package='minicar_hw',
            executable='arduino_bridge.py',
            name='arduino_bridge',
            output='screen',
            condition=IfCondition(use_arduino),
            parameters=[params, {'port': serial_port,
                                 'rpm_model': ParameterValue(LaunchConfiguration('rpm_model'), value_type=bool),
                                 'rpm_model_kind': LaunchConfiguration('rpm_model_kind'),
                                 'rpm_model_esc_gain': ParameterValue(LaunchConfiguration('rpm_model_esc_gain'), value_type=float),
                                 'rpm_model_fwd_offset': ParameterValue(LaunchConfiguration('rpm_model_fwd_offset'), value_type=float),
                                 'rpm_model_max_throttle': ParameterValue(LaunchConfiguration('rpm_model_max_throttle'), value_type=float)}],
        ),
        Node(
            package='minicar_hw',
            executable='camera_node.py',
            name='camera_node',
            output='screen',
            condition=IfCondition(use_camera),
            parameters=[params],
        ),
    ])
