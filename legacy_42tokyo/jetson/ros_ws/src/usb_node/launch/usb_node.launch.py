#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # USB node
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
        )
    ])
