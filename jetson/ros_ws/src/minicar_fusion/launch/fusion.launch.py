#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""センサフュージョン層 (姿勢 EKF + ローカル占有格子 + スキャンマッチング)。

sim.launch.py が直接 Node を並べていたものを、実機の race.launch.py からも
同じ設定で呼べるように launch へ切り出したもの。設定の定義元は
minicar_fusion/config/fusion.yaml の 1 箇所だけにする。
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('minicar_fusion')
    params = os.path.join(pkg, 'config', 'fusion.yaml')

    use_scan_matching = LaunchConfiguration('use_scan_matching')

    return LaunchDescription([
        # LiDAR を積んでいない構成 (制限部門/LiDAR 故障時) では地図への
        # スキャンマッチングが働かないので、明示的に切れるようにしておく。
        # 切っても占有格子は ToF/超音波/カメラで埋まり、走行自体は続く。
        DeclareLaunchArgument('use_scan_matching', default_value='true',
                              description='LiDAR と既知の壁地図で自己位置を補正する '
                                          '(LiDAR 非搭載時は false)'),

        DeclareLaunchArgument('profile', default_value='safe',
                              description='予選構成 safe|attack (fusion_<profile>.yaml を重ねる)'),
        DeclareLaunchArgument('wheel_speed_window_s', default_value='0.0',
                              description='車輪パルスをならす窓 [s]。実機は 0.3 (RPM が粗い)、sim は 0'),
        DeclareLaunchArgument('reloc_enable', default_value='true',
                              description='false で広域の再位置決め (位置を飛ばす) を止める。通常の照合の小さな補正は残る'),
        DeclareLaunchArgument('zero_wheel_stop_s', default_value='0.0'),
        DeclareLaunchArgument('use_accel_speed', default_value='true'),
        DeclareLaunchArgument('use_magnetometer', default_value='true',
                              description='false で地磁気を向きの補正に使わない (ジャイロ + 地図照合だけ)'),
        DeclareLaunchArgument('stall_flag', default_value='false',
                              description='LiDAR で「止められている」を /fusion/stalled に出す (スタック判定用)'),
        DeclareLaunchArgument('stall_check', default_value='false',
                              description='車輪速を LiDAR の景色と突き合わせる (実機 true)'),
        Node(package='minicar_fusion', executable='sensor_fusion.py',
             name='sensor_fusion', output='screen',
             parameters=[params,
                         PathJoinSubstitution([pkg, 'config',
                                               ['fusion_', LaunchConfiguration('profile'), '.yaml']]),
                         {'use_scan_matching': ParameterValue(
                             use_scan_matching, value_type=bool),
                          'use_accel_speed': ParameterValue(
                              LaunchConfiguration('use_accel_speed'), value_type=bool),
                          'use_magnetometer': ParameterValue(
                              LaunchConfiguration('use_magnetometer'), value_type=bool),
                          'reloc_enable': ParameterValue(
                              LaunchConfiguration('reloc_enable'), value_type=bool),
                          'zero_wheel_stop_s': ParameterValue(
                              LaunchConfiguration('zero_wheel_stop_s'), value_type=float),
                          'stall_flag': ParameterValue(
                              LaunchConfiguration('stall_flag'), value_type=bool),
                          'stall_check': ParameterValue(
                              LaunchConfiguration('stall_check'), value_type=bool),
                          'wheel_speed_window_s': ParameterValue(
                              LaunchConfiguration('wheel_speed_window_s'), value_type=float)}]),
    ])
