#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        
        # -------------------------
        # Remote Control mode
        # -------------------------
        Node(
            package='rc_mode',
            executable='rc_mode.py',
            name='rc_mode',
            output='screen'
        ),
        
        # -------------------------
        # USB node
        # -------------------------
        Node(
            package='usb_node',
            executable='usb_node.py',
            name='usb_node',
            output='screen',
            parameters=[
                {'steer_min_us': 1080},
                {'steer_max_us': 1880},
                {'throttle_min_us': 1100},
                {'throttle_max_us': 1900},
            ],
        ),
        
        # -------------------------
        # IMUノード（MPU9250/Madgwickフィルタ）
        # -------------------------
        Node(
            package='imu_node',
            executable='mpu9250.py',
            name='mpu9250',
            output='screen'
        ),
        Node(
            package='imu_node',
            executable='imu_node.py',
            name='imu_node',
            output='screen'
        ),
        
        # -------------------------
        # Odometry（TF: odom→base_link）
        # -------------------------
        Node(
            package='odometry',
            executable='odometry.py',
            name='odometry',
            output='screen',
            parameters=[
                {'yaw_filter_alpha': 0.2},
                {'vel_time_constant': 0.15},
                {'yaw_rate_time_constant': 0.1},
            ]
        ),

        # -------------------------
        # ToF node
        # -------------------------
        Node(
            package='tof_node',
            executable='tof_node.py',
            name='tof_node',
            output='screen'
        ),
    ])
