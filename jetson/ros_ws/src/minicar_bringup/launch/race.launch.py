#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
本番走行の起動ファイル。これ 1 つで全ノードが立ち上がる。

予選ラウンド (3周タイムアタック):
    ros2 launch minicar_bringup race.launch.py mode:=qualify

決勝ラウンド (3分レース + 駐車チャレンジ):
    ros2 launch minicar_bringup race.launch.py mode:=final start_lane:=2

LiDAR を積まない / 故障した場合 (ToF x4 + 超音波 x2 + カメラだけで走る):
    ros2 launch minicar_bringup race.launch.py use_lidar:=false

反応制御だけの従来構成に戻す (フュージョンとプランナを止める。切り分け用):
    ros2 launch minicar_bringup race.launch.py use_fusion:=false

スタート:
    ros2 topic pub -1 /run std_msgs/Bool "data: true"
    (jetson/scripts/start.sh)

停止:
    ros2 topic pub -1 /run std_msgs/Bool "data: false"
    (jetson/scripts/stop.sh)

★ レギュレーション上、走行制御は車載で完結させる必要がある。
   /run はスタート合図として 1 回送るだけにすること。

★ ノード構成は minicar_sim/launch/sim.launch.py と対応させてある。
   sim で検証した構成をそのまま実車で動かすため、どちらかにノードを
   足したらもう一方にも足すこと。
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    hw = get_package_share_directory('minicar_hw')
    loc = get_package_share_directory('minicar_localization')
    perc = get_package_share_directory('minicar_perception')
    ctrl = get_package_share_directory('minicar_control')
    beh = get_package_share_directory('minicar_behavior')
    fus = get_package_share_directory('minicar_fusion')
    plan = get_package_share_directory('minicar_planning')

    mode = LaunchConfiguration('mode')
    start_lane = LaunchConfiguration('start_lane')
    debug_view = LaunchConfiguration('debug_view')
    serial_port = LaunchConfiguration('serial_port')
    use_parking = LaunchConfiguration('use_parking')
    use_lidar = LaunchConfiguration('use_lidar')
    use_fusion = LaunchConfiguration('use_fusion')
    lidar_ip = LaunchConfiguration('lidar_ip')
    route_name = LaunchConfiguration('route_name')

    def include(pkg_share, name, args=None, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', name)),
            launch_arguments=(args or {}).items(),
            condition=condition,
        )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='qualify',
                              description='qualify (3周タイムアタック) | final (3分レース)'),
        DeclareLaunchArgument('start_lane', default_value='1',
                              description='スタートレーン 1/2/3 → 駐車枠 P1/P2/P3'),
        DeclareLaunchArgument('debug_view', default_value='false',
                              description='知覚のデバッグ画像を publish する'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_parking', default_value='true',
                              description='駐車チャレンジ関連ノードを起動する'),
        DeclareLaunchArgument('use_lidar', default_value='true',
                              description='北陽 UST-20LX を使う (無制限部門)。'
                                          'false なら ToF/超音波/カメラだけで走る'),
        DeclareLaunchArgument('lidar_ip', default_value='192.168.0.10',
                              description='UST-20LX の IP アドレス'),
        DeclareLaunchArgument('use_fusion', default_value='true',
                              description='センサフュージョン + 経路計画を使う。'
                                          'false で反応制御だけの構成 (切り分け用)'),
        DeclareLaunchArgument('route_name', default_value='shortcut',
                              description='shortcut=②坂道ショートカット経由 / outer=外周'),

        LogInfo(msg=['起動モード: ', mode, ' / スタートレーン: ', start_lane,
                     ' / LiDAR: ', use_lidar, ' / フュージョン: ', use_fusion]),

        include(hw, 'hw.launch.py', {'serial_port': serial_port}),

        # LiDAR (無制限部門)。/scan の供給元。
        include(hw, 'lidar.launch.py', {'lidar_ip': lidar_ip},
                condition=IfCondition(use_lidar)),

        include(loc, 'localization.launch.py'),
        include(perc, 'perception.launch.py', {'debug_view': debug_view,
                                               'use_parking': use_parking}),

        # 測距 (LiDAR/ToF/超音波) + カメラ + IMU を融合して、姿勢・自己位置と
        # ローカル占有格子を作る。スキャンマッチングは LiDAR がある時だけ。
        include(fus, 'fusion.launch.py',
                {'use_scan_matching': use_lidar},
                condition=IfCondition(use_fusion)),

        # 大域走路の参照 + その格子の上で経路を引くローカルプランナ。
        include(plan, 'planning.launch.py', {'route_name': route_name},
                condition=IfCondition(use_fusion)),

        include(ctrl, 'control.launch.py', {'use_parking': use_parking,
                                            'use_planner': use_fusion}),
        include(beh, 'behavior.launch.py', {'mode': mode,
                                            'start_lane': start_lane,
                                            'use_planner': use_fusion}),
    ])
