#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""経路計画層 (大域走路の参照 + 円弧ローカルプランナ)。

path_follow_controller は minicar_control 側で起動する (他のコントローラと
同じ場所にまとめたいため) が、パラメータは planning.yaml を共有している。
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    pkg = get_package_share_directory('minicar_planning')
    params = os.path.join(pkg, 'config', 'planning.yaml')

    route_name = LaunchConfiguration('route_name')

    # v_max:=<m/s> が与えられた時だけ local_planner の速度計画も絞る
    # (control.launch.py の同名引数と揃える。空なら yaml のまま)。
    v = context.launch_configurations.get('v_max', '').strip()
    v_over = {'v_max': float(v), 'v_max_straight': float(v)} if v else {}

    return [
        Node(package='minicar_planning', executable='route_guide.py',
             name='route_guide', output='screen',
             parameters=[params, {'route_name': route_name}]),

        Node(package='minicar_planning', executable='local_planner.py',
             name='local_planner', output='screen',
             parameters=[params, v_over]),

        # 判断層: 幅ゲート (決勝のみ着手)。横オフセット 1 本を MPPI へ渡す。
        Node(package='minicar_planning', executable='overtake_gate.py',
             name='overtake_gate', output='screen',
             parameters=[params]),
    ]


def generate_launch_description():
    return LaunchDescription([
        # ②坂道ショートカット経由 (28.3m) か外周 (38.1m) か。
        # 経路を変えたら minicar_localization の lap_length_m も合わせること。
        DeclareLaunchArgument('route_name', default_value='shortcut',
                              description='shortcut=②坂道ショートカット経由 / outer=外周'),
        DeclareLaunchArgument('v_max', default_value='',
                              description='速度上限 [m/s] の一括上書き。空なら yaml のまま'),
        OpaqueFunction(function=_nodes),
    ])
