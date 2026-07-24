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
            package='vehicle_sim',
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
        # Wall State
        # -------------------------
#        Node(
#            package='wall_state',
#            executable='wall_state_node.py',
#            name='wall_state',
#            output='screen',
#            parameters=[
#                {'L_x': 0.10},
#                {'d_ref': 0.30},
#                {'range_max_valid': 3.0},
#                {'alpha_dist': 0.5},
#                {'alpha_yaw': 0.2},
#                {'update_period': 0.05},
#            ]
#        ),

        # -------------------------
        # Controller Node
        # -------------------------
#        Node(
#            package='ctrl_node',
#            executable='ctrl_node.py',
#            name='ctrl_node',
#            output='screen',
#        ),

        # -------------------------
        # Path Planner
        # -------------------------
#        Node(
#            package='path_node',
#            executable='path_node.py',
#            name='path_node',
#            output='screen',
#            parameters=[
#                {'v_nominal': 0.5},
#                {'v_slow': 0.2},
#                {'stop_dist': 0.25},
#                {'slow_dist': 0.50},
#                {'back_time': 0.5},
#                {'avoid_time': 0.6},
#                {'avoid_turn_speed': 0.8},
#            ]
#        ),



        # -------------------------
        # Controller Node
        # -------------------------
        Node(
            package='ai_drive',
            executable='ai_drive.py',
            name='ai_drive',
            output='screen',
        ),
    ])
