#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rc_mode',
            executable='rc_mode.py',
            name='rc_mode',
            output='screen'
        )
    ])
