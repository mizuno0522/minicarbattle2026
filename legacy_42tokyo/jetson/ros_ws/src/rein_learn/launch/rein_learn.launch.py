#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Controller Node for Reinforcement Learning
        Node(
            package='rein_learn',
            executable='ctrl_node.py',
            name='rein_learn',
            output='screen'
        ),
    ])
