#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Path Plannner node
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_planner_node',
            output='screen',
            parameters=[
                {'v_nominal': 0.5},
                {'v_slow': 0.2},
                {'stop_dist': 0.25},
                {'slow_dist': 0.50},
                {'back_time': 0.4},
                {'avoid_time': 0.6},
                {'avoid_turn_speed': 0.8},
            ]
        ),
    ])
