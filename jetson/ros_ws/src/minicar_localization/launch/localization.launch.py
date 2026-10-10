#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自己位置推定層 (IMU + オドメトリ + 周回カウンタ)。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('minicar_localization')
    params = os.path.join(pkg, 'config', 'localization.yaml')

    use_imu_hw = LaunchConfiguration('use_imu_hw')

    return LaunchDescription([
        DeclareLaunchArgument('use_imu_hw', default_value='true',
                              description='false にすると実 IMU を起動しない (sim 用)'),
        # スタート姿勢 (地図座標)。0,0,0 のままだと融合の初期姿勢が地図と合わず、
        # 地図照合が外れたまま走り出す (実機 2026-10-10: 適合度 0.25・loc_doubt)
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),

        Node(package='minicar_localization', executable='mpu9250_node.py',
             name='mpu9250_node', output='screen',
             condition=IfCondition(use_imu_hw),
             parameters=[params]),

        Node(package='minicar_localization', executable='imu_filter_node.py',
             name='imu_filter_node', output='screen',
             parameters=[params]),

        Node(package='minicar_localization', executable='odometry_node.py',
             name='odometry_node', output='screen',
             parameters=[params, {
                 'start_x': ParameterValue(LaunchConfiguration('start_x'), value_type=float),
                 'start_y': ParameterValue(LaunchConfiguration('start_y'), value_type=float),
                 'start_yaw': ParameterValue(LaunchConfiguration('start_yaw'), value_type=float)}]),

        Node(package='minicar_localization', executable='lap_counter.py',
             name='lap_counter', output='screen',
             parameters=[params]),
    ])
