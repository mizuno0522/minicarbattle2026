#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""知覚層 (コリドー検出 / 矢印 / 路面 / 区間 / 駐車枠)。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('minicar_perception')
    params = os.path.join(pkg, 'config', 'perception.yaml')
    vehicle_params = PathJoinSubstitution([pkg, 'config', ['vehicle_', LaunchConfiguration('vehicle'), '.yaml']])

    debug = LaunchConfiguration('debug_view')
    use_parking = LaunchConfiguration('use_parking')
    use_opponent = LaunchConfiguration('use_opponent')
    cam = LaunchConfiguration('camera_for_driving')

    def cam_topic(name):
        # camera_for_driving:=false (予選) ではカメラ由来の出力を /camera_debug/ に逃がし、
        # 走行系 (fusion・surface・zone・BT・controller) には届けない。録画には残る
        return PythonExpression(["'", name, "' if '", cam, "'.lower() == 'true' else '/camera_debug", name, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('vehicle', default_value='m05', description='車両 m05|tt02'),
        DeclareLaunchArgument('debug_view', default_value='false',
                              description='デバッグ画像を publish する'),
        DeclareLaunchArgument('use_parking', default_value='true',
                              description='駐車枠検出を起動する (決勝のみ必要)'),
        DeclareLaunchArgument('use_opponent', default_value='true',
                              description='他車検出を起動する (決勝の3台同時走行で必要)'),
        DeclareLaunchArgument('camera_for_driving', default_value='true',
                              description='false=カメラはデバッグ録画のみで走行に使わない (予選の方針。'
                                          'race.launch が mode:=qualify で false にする)'),

        Node(package='minicar_perception', executable='lane_detector.py',
             name='lane_detector', output='screen',
             parameters=[params, {'debug_view': debug}],
             # 対地速度はモードに依らず走行に使わない (トンネル内は画像が取れず、速いと位相相関が外れて
             # ほぼ 0 を出す。速度は IMU・車輪・LiDAR から出す。ユーザー方針 2026-09-28)
             remappings=[('/lane_info', cam_topic('/lane_info')),
                         ('/perception/ground_speed', '/camera_debug/perception/ground_speed')]),

        Node(package='minicar_perception', executable='arrow_detector.py',
             name='arrow_detector', output='screen',
             parameters=[params, {'debug_view': debug}],
             remappings=[('/arrow_sign', cam_topic('/arrow_sign'))]),

        Node(package='minicar_perception', executable='surface_estimator.py',
             name='surface_estimator', output='screen',
             parameters=[params]),

        Node(package='minicar_perception', executable='zone_estimator.py',
             name='zone_estimator', output='screen',
             parameters=[params, vehicle_params],
             remappings=[('/camera/brightness', cam_topic('/camera/brightness'))]),

        Node(package='minicar_perception', executable='parking_detector.py',
             name='parking_detector', output='screen',
             condition=IfCondition(use_parking),
             parameters=[params, vehicle_params, {'debug_view': debug}],
             remappings=[('/parking_target', cam_topic('/parking_target'))]),

        Node(package='minicar_perception', executable='opponent_detector.py',
             name='opponent_detector', output='screen',
             condition=IfCondition(use_opponent),
             parameters=[params, {'debug_view': debug}],
             remappings=[('/opponent_info', cam_topic('/opponent_info'))]),
    ])
