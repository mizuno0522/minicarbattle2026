#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tof_node',
            executable='tof_node.py',
            name='tof_node',
            output='screen'
        )
    ])
