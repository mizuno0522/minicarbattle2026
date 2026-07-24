#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
本番走行の起動ファイル。これ 1 つで全ノードが立ち上がる。

予選ラウンド (3周タイムアタック):
    ros2 launch minicar_bringup race.launch.py mode:=qualify

決勝ラウンド (3分レース + 駐車チャレンジ):
    ros2 launch minicar_bringup race.launch.py mode:=final start_lane:=2

スタート:
    ros2 topic pub -1 /run std_msgs/Bool "data: true"
    (jetson/scripts/start.sh)

停止:
    ros2 topic pub -1 /run std_msgs/Bool "data: false"
    (jetson/scripts/stop.sh)

★ レギュレーション上、走行制御は車載で完結させる必要がある。
   /run はスタート合図として 1 回送るだけにすること。
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    hw = get_package_share_directory('minicar_hw')
    loc = get_package_share_directory('minicar_localization')
    perc = get_package_share_directory('minicar_perception')
    ctrl = get_package_share_directory('minicar_control')
    beh = get_package_share_directory('minicar_behavior')

    mode = LaunchConfiguration('mode')
    start_lane = LaunchConfiguration('start_lane')
    debug_view = LaunchConfiguration('debug_view')
    serial_port = LaunchConfiguration('serial_port')
    use_parking = LaunchConfiguration('use_parking')

    def include(pkg_share, name, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', name)),
            launch_arguments=(args or {}).items(),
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

        LogInfo(msg=['起動モード: ', mode, ' / スタートレーン: ', start_lane]),

        include(hw, 'hw.launch.py', {'serial_port': serial_port}),
        include(loc, 'localization.launch.py'),
        include(perc, 'perception.launch.py', {'debug_view': debug_view,
                                               'use_parking': use_parking}),
        include(ctrl, 'control.launch.py', {'use_parking': use_parking}),
        include(beh, 'behavior.launch.py', {'mode': mode,
                                            'start_lane': start_lane}),
    ])
