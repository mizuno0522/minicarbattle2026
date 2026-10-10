#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
較正・調整用の起動。走行はせず、センサとデバッグ画像だけを流す。

    ros2 launch minicar_bringup calibration.launch.py

確認手順:
  1. rqt_image_view で /lane/debug_image を見て、
     緑のオーバーレイが走行可能領域と一致するか確認する
     → ずれていれば perception.yaml の floor_ab_threshold などを調整
  2. /arrow/debug_image で矢印標識が黄枠で囲まれるか確認する
  3. ros2 topic echo /camera/brightness をトンネル内外で比較し、
     zone_estimator の tunnel_enter_brightness を決める
  4. ros2 topic echo /imu/vibration_rms をでこぼこ道で確認し、
     rough_vibration_th を決める
  5. ros2 topic echo /distance で 1 周の距離を実測し、
     lap_counter の lap_length_m を更新する
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    hw = get_package_share_directory('minicar_hw')
    loc = get_package_share_directory('minicar_localization')
    perc = get_package_share_directory('minicar_perception')

    serial_port = LaunchConfiguration('serial_port')

    def include(pkg_share, name, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', name)),
            launch_arguments=(args or {}).items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),

        # 実機はカメラを外してある (2026-10-10)。積み直したら use_camera:=true
        DeclareLaunchArgument('use_camera', default_value='false'),
        include(hw, 'hw.launch.py', {'serial_port': serial_port,
                                     'use_camera': LaunchConfiguration('use_camera')}),
        include(loc, 'localization.launch.py'),
        # デバッグ画像を必ず出す。制御と BT は起動しないので車は動かない。
        include(perc, 'perception.launch.py', {'debug_view': 'true',
                                               'use_camera': LaunchConfiguration('use_camera'),
                                               'use_parking': 'true'}),
    ])
