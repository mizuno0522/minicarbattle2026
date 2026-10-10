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
    has_cam = IfCondition(LaunchConfiguration('use_camera'))
    lane_drv = LaunchConfiguration('camera_lane_driving')
    opp_drv = LaunchConfiguration('camera_opponent_driving')

    def cam_topic(name):
        # camera_for_driving:=false (予選) ではカメラ由来の出力を /camera_debug/ に逃がし、
        # 走行系 (fusion・surface・zone・BT・controller) には届けない。録画には残る
        return PythonExpression(["'", name, "' if '", cam, "'.lower() == 'true' else '/camera_debug", name, "'"])

    def cam_topic_if(name, flag):
        # 決勝でも、評価が済むまで走行系に届けない (flag:=true のときだけ cam_topic と同じ)
        return PythonExpression(["'", name, "' if ('", cam, "'.lower() == 'true' and '", flag,
                                 "'.lower() == 'true') else '/camera_debug", name, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('vehicle', default_value='m05', description='車両 m05|tt02'),
        DeclareLaunchArgument('debug_view', default_value='false',
                              description='デバッグ画像を publish する'),
        # カメラを積んでいない車では画像を読むノードを起動しない (路面・区間の推定は IMU と自己位置で動くので残す)。
        # sim の vehicle_stack.launch.py の use_camera と同じ切り分け
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='false=カメラなし。走路・矢印・駐車枠・他車の検出を起動しない'),
        DeclareLaunchArgument('use_parking', default_value='true',
                              description='駐車枠検出を起動する (決勝のみ必要)'),
        DeclareLaunchArgument('use_opponent', default_value='true',
                              description='他車検出を起動する (決勝の3台同時走行で必要)'),
        # ✎ 2026-10-01: 決勝でも走路・他車・駐車枠のカメラの出力は走行系に入れない (矢印と明るさだけ使う)。sim で他車の検出は
        # 0% (上から見た図では車が縁まで伸びて「島」にならない・床の色の覚え方が白いマットで崩れる)、走路の検出は真値との
        # 相関 0.06〜0.12 で、評価されないまま MPPI・自己位置・BT に入っていた (docs/final3_logic_tree.md D)
        DeclareLaunchArgument('camera_lane_driving', default_value='false',
                              description='true=決勝で走路の検出 (/lane_info) を走行系に入れる (評価が済むまで false)'),
        DeclareLaunchArgument('camera_opponent_driving', default_value='false',
                              description='true=決勝で他車の検出 (/opponent_info) を MPPI に入れる (評価が済むまで false)'),
        DeclareLaunchArgument('camera_for_driving', default_value='true',
                              description='false=カメラはデバッグ録画のみで走行に使わない (予選の方針。'
                                          'race.launch が mode:=qualify で false にする)'),

        Node(package='minicar_perception', executable='lane_detector.py',
             name='lane_detector', output='screen',
             condition=has_cam,
             parameters=[params, {'debug_view': debug}],
             # 対地速度はモードに依らず走行に使わない (トンネル内は画像が取れず、速いと位相相関が外れて
             # ほぼ 0 を出す。速度は IMU・車輪・LiDAR から出す。ユーザー方針 2026-09-28)
             remappings=[('/lane_info', cam_topic_if('/lane_info', lane_drv)),
                         ('/perception/ground_speed', '/camera_debug/perception/ground_speed')]),

        Node(package='minicar_perception', executable='arrow_detector.py',
             name='arrow_detector', output='screen',
             condition=has_cam,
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
             condition=IfCondition(PythonExpression(
                 ["'", LaunchConfiguration('use_camera'), "'.lower() == 'true' and '", use_parking, "'.lower() == 'true'"])),
             parameters=[params, vehicle_params, {'debug_view': debug}],
             # 駐車は地図と自己位置で行う (9/28〜)。枠の検出は記録だけ
             remappings=[('/parking_target', '/camera_debug/parking_target')]),

        Node(package='minicar_perception', executable='opponent_detector.py',
             name='opponent_detector', output='screen',
             condition=IfCondition(PythonExpression(
                 ["'", LaunchConfiguration('use_camera'), "'.lower() == 'true' and '", use_opponent, "'.lower() == 'true'"])),
             parameters=[params, {'debug_view': debug}],
             remappings=[('/opponent_info', cam_topic_if('/opponent_info', opp_drv))]),
    ])
