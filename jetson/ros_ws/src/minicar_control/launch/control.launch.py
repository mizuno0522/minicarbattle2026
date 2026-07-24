#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""制御層 (アービタ + 各コントローラ)。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('minicar_control')
    params = os.path.join(pkg, 'config', 'control.yaml')

    use_parking = LaunchConfiguration('use_parking')
    use_opponent = LaunchConfiguration('use_opponent')

    return LaunchDescription([
        DeclareLaunchArgument('use_parking', default_value='true'),
        DeclareLaunchArgument('use_opponent', default_value='true',
                              description='他車追い越しコントローラを起動する (決勝)'),

        Node(package='minicar_control', executable='cmd_arbiter.py',
             name='cmd_arbiter', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='lane_follow_controller.py',
             name='lane_follow_controller', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='wall_follow_controller.py',
             name='wall_follow_controller', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='recovery_controller.py',
             name='recovery_controller', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='overtake_controller.py',
             name='overtake_controller', output='screen',
             condition=IfCondition(use_opponent), parameters=[params]),

        Node(package='minicar_control', executable='parking_controller.py',
             name='parking_controller', output='screen',
             condition=IfCondition(use_parking), parameters=[params]),
    ])
