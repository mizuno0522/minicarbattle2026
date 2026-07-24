#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # -------------------------
        # USB node
        # -------------------------
        Node(
            package='usb_node',
            executable='usb_node.py',
            name='usb_node',
            output='screen',
            parameters=[
                {'steer_min_us': 1500},
                {'steer_max_us': 1980},
                {'throttle_min_us': 1100},
                {'throttle_max_us': 1900},
            ],
        ),
        # -------------------------
        # IMUノード（MPU6050/Madgwickフィルタ）
        # -------------------------
        Node(
            package='imu_node',
            executable='mpu6050.py',
            name='mpu6050',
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
        # Wall State
        # -------------------------
        Node(
            package='wall_state',
            executable='wall_state_node.py',
            name='wall_state',
            output='screen',
            parameters=[
                {'L_x': 0.10},
                {'d_ref': 0.30},
                {'range_max_valid': 3.0},
                {'alpha_dist': 0.5},
                {'alpha_yaw': 0.2},
                {'update_period': 0.05},
            ]
        ),

        # -------------------------
        # Controller Node
        # -------------------------
        Node(
            package='ctrl_node',
            executable='ctrl_node.py',
            name='ctrl_node',
            output='screen',
        ),

        # -------------------------
        # Path Planner
        # -------------------------
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_node',
            output='screen',
            parameters=[
                {'v_nominal': 0.5},
                {'v_slow': 0.2},
                {'stop_dist': 0.25},
                {'slow_dist': 0.50},
                {'back_time': 0.5},
                {'avoid_time': 0.6},
                {'avoid_turn_speed': 0.8},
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
