#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='map_srv',
            executable='map_srv.py',
            name='map_srv',
            output='screen'
        )
    ])
