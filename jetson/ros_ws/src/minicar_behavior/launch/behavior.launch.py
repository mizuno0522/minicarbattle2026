#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""意思決定層 (BehaviorTree + レース進行管理)。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('minicar_behavior')
    params = os.path.join(pkg, 'config', 'behavior.yaml')

    mode = LaunchConfiguration('mode')
    start_lane = LaunchConfiguration('start_lane')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='qualify',
                              description='qualify | final'),
        DeclareLaunchArgument('start_lane', default_value='1',
                              description='スタートレーン 1/2/3 (駐車枠 P1/P2/P3)'),

        Node(package='minicar_behavior', executable='race_manager.py',
             name='race_manager', output='screen',
             parameters=[params, {'mode': mode, 'start_lane': start_lane}]),

        Node(package='minicar_behavior', executable='behavior_tree_node.py',
             name='behavior_tree_node', output='screen',
             parameters=[params]),
    ])
