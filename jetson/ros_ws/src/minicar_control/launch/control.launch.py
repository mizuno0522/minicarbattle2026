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

    plan_params = os.path.join(
        get_package_share_directory('minicar_planning'), 'config', 'planning.yaml')

    use_parking = LaunchConfiguration('use_parking')
    use_opponent = LaunchConfiguration('use_opponent')
    use_planner = LaunchConfiguration('use_planner')

    return LaunchDescription([
        DeclareLaunchArgument('use_parking', default_value='true'),
        DeclareLaunchArgument('use_opponent', default_value='true',
                              description='他車追い越しコントローラを起動する (決勝)'),
        DeclareLaunchArgument('use_planner', default_value='true',
                              description='ローカルプランナの経路を追従する '
                                          'path_follow_controller を起動する'),

        Node(package='minicar_control', executable='cmd_arbiter.py',
             name='cmd_arbiter', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='lane_follow_controller.py',
             name='lane_follow_controller', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='wall_follow_controller.py',
             name='wall_follow_controller', output='screen', parameters=[params]),

        # 経路追従。パラメータは control.yaml ではなく planning.yaml 側
        # (プランナと同じ幾何・速度の定義を共有するため)。
        Node(package='minicar_control', executable='path_follow_controller.py',
             name='path_follow_controller', output='screen',
             condition=IfCondition(use_planner), parameters=[plan_params]),

        # 弧長刻み MPPI (台帳 v2 の唯一の追従器)。behavior.yaml の use_mppi が
        # true のとき BT がこれを選び、不健全時は path_follow に縮退する。
        # パラメータは path_follow と同じく planning.yaml 側。
        Node(package='minicar_control', executable='mppi_controller.py',
             name='mppi_controller', output='screen',
             condition=IfCondition(use_planner), parameters=[plan_params]),

        Node(package='minicar_control', executable='recovery_controller.py',
             name='recovery_controller', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='overtake_controller.py',
             name='overtake_controller', output='screen',
             condition=IfCondition(use_opponent), parameters=[params]),

        Node(package='minicar_control', executable='parking_controller.py',
             name='parking_controller', output='screen',
             condition=IfCondition(use_parking), parameters=[params]),
    ])
