#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LiDAR (北陽 UST-20LX) の起動。無制限部門のみ。

/scan の利用者:
  minicar_fusion/sensor_fusion … 占有格子 + 既知の壁地図へのスキャンマッチング
                                  (①漆黒トンネルでの自己位置と、決勝の他車検出)

LiDAR を積まない構成では race.launch.py に use_lidar:=false を渡す。
そのときフュージョンは ToF x6 + 超音波 x2 + カメラだけで格子を作り、
スキャンマッチングは自動的に無効になる。
"""

import os
from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('minicar_hw')
    params = os.path.join(pkg, 'config', 'lidar.yaml')

    ip_address = LaunchConfiguration('lidar_ip')

    actions = [
        DeclareLaunchArgument('lidar_ip', default_value='192.168.0.10',
                              description='UST-20LX の IP アドレス'),
    ]

    # ドライバが入っていないと Node の解決で launch 全体が例外で落ち、
    # 1 ノードも起動しない = 車がまったく動かない。当日それは最悪なので、
    # 大きく警告したうえで LiDAR 抜きの構成で走り続ける。
    # 走行スタックは /scan が無くても ToF x6 + 超音波 x2 + カメラで動く。
    try:
        get_package_share_directory('urg_node')
    except PackageNotFoundError:
        actions.append(LogInfo(msg=[
            '\n'
            '*********************************************************\n'
            '★ urg_node が見つかりません。LiDAR 無しで起動を続行します。\n'
            '   導入: sudo apt install -y ros-humble-urg-node\n'
            '   意図的に LiDAR を積まないなら use_lidar:=false を渡すこと\n'
            '   (この警告が出なくなり、地図照合も明示的に切れる)。\n'
            '*********************************************************']))
        return LaunchDescription(actions)

    actions.append(
        Node(package='urg_node', executable='urg_node_driver',
             name='urg_node', output='screen',
             parameters=[params, {'ip_address': ip_address}],
             remappings=[('scan', '/scan')]))
    return LaunchDescription(actions)
