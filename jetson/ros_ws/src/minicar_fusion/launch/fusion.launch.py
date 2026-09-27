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
        Node(package='minicar_fusion', executable='sensor_fusion.py',
             name='sensor_fusion', output='screen',
             parameters=[params,
                         PathJoinSubstitution([pkg, 'config',
                                               ['fusion_', LaunchConfiguration('profile'), '.yaml']]),
                         {'use_scan_matching': ParameterValue(
                             use_scan_matching, value_type=bool)}]),
    ])
