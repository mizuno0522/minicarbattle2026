#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LiDAR (北陽 UST-20LX) の起動。無制限部門のみ。

/scan の利用者:
  minicar_fusion/sensor_fusion … 占有格子 + 既知の壁地図へのスキャンマッチング
                                  (①漆黒トンネルでの自己位置と、決勝の他車検出)

LiDAR を積まない構成では race.launch.py に use_lidar:=false を渡す。
そのときフュージョンは ToF x4 + 超音波 x2 + カメラだけで格子を作り、
スキャンマッチングは自動的に無効になる。

**base_link → laser の静的 TF もここで出す。** 実機の urg_node は
frame_id='laser' で配信するので、TF が無いと RViz が /scan を描けない
(sim の vehicle_sim は frame_id='base_link' で出すので TF 不要)。
値は minicar_fusion/config/fusion.yaml の `lidar_mount_*` を読んで使う。
sensor_fusion が点群を base_link へ移すのにも同じ値を使っているので、
**取付位置の定義元は fusion.yaml 1 箇所**になる。
"""

import math
import os

import yaml

from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _lidar_mount():
    """fusion.yaml から LiDAR の取付位置を読む (読めなければ原点)。"""
    try:
        path = os.path.join(get_package_share_directory('minicar_fusion'),
                            'config', 'fusion.yaml')
        with open(path, 'r') as f:
            p = yaml.safe_load(f)['sensor_fusion']['ros__parameters']
        return (float(p.get('lidar_mount_x_m', 0.0)),
                float(p.get('lidar_mount_y_m', 0.0)),
                float(p.get('lidar_mount_yaw_rad', 0.0)))
    except Exception:  # noqa: BLE001
        return (0.0, 0.0, 0.0)


def generate_launch_description():
    pkg = get_package_share_directory('minicar_hw')
    params = os.path.join(pkg, 'config', 'lidar.yaml')

    ip_address = LaunchConfiguration('lidar_ip')
    mx, my, myaw = _lidar_mount()

    actions = [
        DeclareLaunchArgument('lidar_ip', default_value='192.168.0.10',
                              description='UST-20LX の IP アドレス'),
        # 高さは 2D スタックでは使わない (RViz の見た目だけ)。
        DeclareLaunchArgument('lidar_mount_z_m', default_value='0.10',
                              description='LiDAR の取付高さ (TF 表示用)'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='base_link_to_laser', output='log',
             arguments=['--x', str(mx), '--y', str(my),
                        '--z', LaunchConfiguration('lidar_mount_z_m'),
                        '--yaw', str(myaw), '--pitch', '0', '--roll', '0',
                        '--frame-id', 'base_link',
                        '--child-frame-id', 'laser']),
        LogInfo(msg=f'LiDAR 取付 (fusion.yaml より): '
                    f'x={mx:.3f}m y={my:.3f}m yaw={math.degrees(myaw):.1f}deg'),
    ]

    # ドライバが入っていないと Node の解決で launch 全体が例外で落ち、
    # 1 ノードも起動しない = 車がまったく動かない。当日それは最悪なので、
    # 大きく警告したうえで LiDAR 抜きの構成で走り続ける。
    # 走行スタックは /scan が無くても ToF x4 + 超音波 x2 + カメラで動く。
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
             # ★ 応急 (2026-10-10): LiDAR が前下がりで床を拾うあいだ、環境変数で出力先を
             #    /scan_raw に変え、床の点を捨てるフィルタを挟めるようにする。未設定なら従来どおり /scan
             remappings=[('scan', os.environ.get('MINICAR_SCAN_TOPIC', '/scan'))]))
    return LaunchDescription(actions)
