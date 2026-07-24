#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # -------------------------
        # Map server
        # -------------------------
        Node(
            package='map_srv',
            executable='map_srv.py',
            name='map_srv',
            output='screen'
        ),
        Node(
            package='map_srv',
            executable='track_visualizer.py',
            name='track_visualizer',
            output='screen',
            parameters=[
                {'frame_id': 'map'},
                {'max_markers': 1000},
                {'scale': 0.05},
                {'v_min': 0.1},
                {'v_max': 1.0},
            ]
        ),

        # -------------------------
        # Vehicle simulator
        # -------------------------
        Node(
            package='usb_node',
            executable='vehicle_sim.py',
            name='vehicle_sim',
            output='screen'
        ),

        # -------------------------
        # IMU simulator
        # -------------------------
        Node(
            package='imu_node',
            executable='imu_sim.py',
            name='imu_sim',
            output='screen',
            parameters=[
                {"delay_sec": 0.07},
                {"noise_std": 0.004},
                {"noise_uniform": 0.003},
                {"bias_walk": 0.0003},
            ]
        ),

        # -------------------------
        # Odometry（TF: odom→base_link）
        # -------------------------
        Node(
            package='odometry',
            executable='odom_sim.py',
            name='odometry',
            output='screen',
            parameters=[
                {'yaw_filter_alpha': 0.2},
                {'vel_time_constant': 0.15},
                {'sensor_delay': 0.02},
            ]
        ),

        # -------------------------
        # Sonar simulator（TF lookup: map→base_link）
        # -------------------------
        Node(
            package='usb_node',
            executable='sonar_sim.py',
            name='sonar_sim',
            output='screen',
            parameters=[
                {'noise_base': 0.01},
                {'noise_k': 0.02},
                {'delay_mean': 0.05},
                {'delay_jitter': 0.02},
                {'alpha': 0.5},
            ]
        ),

        # -------------------------
        # Remote Control mode
        # -------------------------
        Node(
            package='rc_mode',
            executable='rc_mode.py',
            name='rc_mode',
            output='screen'
        ),
    ])
