#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # ----------------------------------------------------
        # IMU simulator （/cmd_vel に連動 → /imu/orientation）
        # ----------------------------------------------------
        Node(
            package='imu_node',
            executable='imu_sim.py',
            name='imu_node',
            output='screen',
            parameters=[
                {"delay_sec": 0.07},
                {"noise_std": 0.004},
                {"noise_uniform": 0.003},
                {"bias_walk": 0.0003},
            ]
        ),
    ])
