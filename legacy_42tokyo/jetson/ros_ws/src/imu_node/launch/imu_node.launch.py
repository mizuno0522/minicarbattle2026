#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # IMUノード（MPU9250）
        Node(
            package='imu_node',
            executable='mpu9250.py',
            name='mpu9250',
            output='screen'
        ),

        # 姿勢推定ノード（Madgwickフィルタ）
        Node(
            package='imu_node',
            executable='imu_node.py',
            name='imu_node',
            output='screen'
        )
    ])
