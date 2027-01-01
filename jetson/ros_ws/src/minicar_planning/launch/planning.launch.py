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
    # 予選構成と車両の切替 (2026-09-27): planning_<profile>.yaml → vehicle_<vehicle>.yaml の順に重ねる
    # (control.launch.py の path_follow / mppi と同じ並び。これまで実車の route_guide /
    #  local_planner には profile が届いていなかった)
    prof = context.launch_configurations.get('profile', 'safe').strip() or 'safe'
    veh = context.launch_configurations.get('vehicle', 'm05').strip() or 'm05'
    profile_params = os.path.join(pkg, 'config', f'planning_{prof}.yaml')
    vehicle_params = os.path.join(pkg, 'config', f'vehicle_{veh}.yaml')

    route_name = LaunchConfiguration('route_name')

    # v_max:=<m/s> が与えられた時だけ local_planner の速度計画も絞る
    # (control.launch.py の同名引数と揃える。空なら yaml のまま)。
    v = context.launch_configurations.get('v_max', '').strip()
    v_over = {'v_max': float(v), 'v_max_straight': float(v)} if v else {}

    far_over = {'far_preview_m': 4.2} if context.launch_configurations.get('line_sight', '').strip().lower() == 'true' else {}

    if context.launch_configurations.get('final_cars', '').strip().lower() == 'true' and context.launch_configurations.get('route_name') == 'next_near':
        far_over['opening_outer'] = 'next_outer'

    # 線ごとの値 (今は近道の next_near だけ)
    line = [os.path.join(pkg, 'config', 'line_next_near.yaml')] if context.launch_configurations.get('route_name') == 'next_near' else []

    return [
        Node(package='minicar_planning', executable='route_guide.py',
             name='route_guide', output='screen',
             parameters=[params, profile_params, vehicle_params, *line, {'route_name': route_name}, far_over]),

        Node(package='minicar_planning', executable='local_planner.py',
             name='local_planner', output='screen',
             parameters=[params, profile_params, vehicle_params, v_over]),

        # 判断層: 幅ゲート (決勝のみ着手)。横オフセット 1 本を MPPI へ渡す。
        Node(package='minicar_planning', executable='overtake_gate.py',
             name='overtake_gate', output='screen',
             parameters=[params, profile_params, vehicle_params]),
    ]


def generate_launch_description():
    return LaunchDescription([
        # ②坂道ショートカット経由 (28.3m) か外周 (38.1m) か。
        # 経路を変えたら minicar_localization の lap_length_m も合わせること。
        DeclareLaunchArgument('profile', default_value='safe',
                              description='予選構成 safe|attack (config/planning_<profile>.yaml を重ねる)'),
        DeclareLaunchArgument('vehicle', default_value='m05',
                              description='車両 m05|tt02 (config/vehicle_<vehicle>.yaml を重ねる)'),
        DeclareLaunchArgument('route_name', default_value='shortcut',
                              description='shortcut=②坂道ショートカット経由 / outer=外周'),
        DeclareLaunchArgument('final_cars', default_value='false', description='決勝用: 他の車を避ける・近道がふさがっていたら外周へ・向かってくる車を A1M8 で見つける (12/31、実車は未走行)'),
        DeclareLaunchArgument('line_sight', default_value='false', description='前方の空きを車の正面ではなく走る線に沿って見る (位置が確かな間だけ。12/31、実車は未走行)'),
        DeclareLaunchArgument('v_max', default_value='',
                              description='速度上限 [m/s] の一括上書き。空なら yaml のまま'),
        OpaqueFunction(function=_nodes),
    ])
