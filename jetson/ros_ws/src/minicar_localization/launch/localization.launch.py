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


def generate_launch_description():
    pkg = get_package_share_directory('minicar_localization')
    params = os.path.join(pkg, 'config', 'localization.yaml')

    use_imu_hw = LaunchConfiguration('use_imu_hw')

    return LaunchDescription([
        DeclareLaunchArgument('use_imu_hw', default_value='true',
                              description='false にすると実 IMU を起動しない (sim 用)'),

        Node(package='minicar_localization', executable='mpu9250_node.py',
             name='mpu9250_node', output='screen',
             condition=IfCondition(use_imu_hw),
             parameters=[params]),

        Node(package='minicar_localization', executable='imu_filter_node.py',
             name='imu_filter_node', output='screen',
             parameters=[params]),

        Node(package='minicar_localization', executable='odometry_node.py',
             name='odometry_node', output='screen',
             parameters=[params]),

        Node(package='minicar_localization', executable='lap_counter.py',
             name='lap_counter', output='screen',
             parameters=[params]),
    ])
