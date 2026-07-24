#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Rule based controller node
        Node(
            package='ctrl_node',
            executable='ctrl_node.py',
            name='ctrl_node',
            output='screen',
            parameters=[
                {'safe_front': 0.50},
                {'safe_side': 0.50},
                {'max_avoid_turn': 0.80},
            ]
        ),
    ])
