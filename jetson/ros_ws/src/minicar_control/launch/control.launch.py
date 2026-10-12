#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""制御層 (アービタ + 各コントローラ)。"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _speed_cap(context):
    """v_max:=<m/s> が与えられた時だけ速度上限を一括で上書きする。

    空文字 (既定) なら各 yaml の値をそのまま使う。10/10 試走会の
    ⑧ MPPI 実機スモーク (v_max 0.6) のように「yaml を編集せずに低速で
    走らせる」ための入口。cmd_arbiter の max_speed_mps を後ろ盾にして、
    速度を自分で決めるコントローラ (lane_follow / mppi) にも同じ値を渡す
    (MPPI は自分の目標速度を知らないと予測がずれるため)。path_follow は
    速度を local_planner の推奨値から取るので、planning.launch.py 側で絞る。
    """
    v = context.launch_configurations.get('v_max', '').strip()
    if not v:
        return {}
    v = float(v)
    return {'max_speed_mps': v, 'v_max': v}


def _nodes(context):
    pkg = get_package_share_directory('minicar_control')
    params = os.path.join(pkg, 'config', 'control.yaml')

    plan_params = os.path.join(
        get_package_share_directory('minicar_planning'), 'config', 'planning.yaml')
    prof = context.launch_configurations.get('profile', 'safe').strip() or 'safe'
    profile_params = os.path.join(
        get_package_share_directory('minicar_planning'), 'config', f'planning_{prof}.yaml')
    ctrl_profile = os.path.join(pkg, 'config', f'control_{prof}.yaml')
    veh = context.launch_configurations.get('vehicle', 'm05').strip() or 'm05'
    plan_vehicle = os.path.join(os.path.dirname(plan_params), f'vehicle_{veh}.yaml')
    ctrl_vehicle = os.path.join(pkg, 'config', f'vehicle_{veh}.yaml')

    use_parking = LaunchConfiguration('use_parking')
    use_opponent = LaunchConfiguration('use_opponent')
    use_planner = LaunchConfiguration('use_planner')

    cap = _speed_cap(context)
    arb_over = {'max_speed_mps': cap['max_speed_mps']} if cap else {}
    # 見込みのスロットルを実機の ESC の式に合わせる (空なら control.yaml の値)
    for arg, name in (('ff_gain', 'throttle_ff_gain'), ('ff_offset', 'throttle_ff_offset'),
                      ('speed_kp', 'speed_kp'), ('speed_kp_brake', 'speed_kp_brake'), ('speed_ki', 'speed_ki')):
        if context.launch_configurations.get(arg, '').strip():
            arb_over[name] = float(context.launch_configurations[arg])
    v_over = {'v_max': cap['v_max']} if cap else {}
    # 予選は単独走行のタイムアタックなので「向かってくる車」の判定は使わない (ユーザー指示 2026-10-12。実機では壁を
    # 誤って拾い、毎走行 1 回ほど 1.0 m/s まで落として約 1 秒失っていた)。決勝 (mode:=final) では従来どおり有効
    onc_over = {'onc_enable': False} if context.launch_configurations.get('mode', '').strip() == 'qualify' else {}

    return [
        Node(package='minicar_control', executable='cmd_arbiter.py',
             name='cmd_arbiter', output='screen', parameters=[params, ctrl_profile, ctrl_vehicle, arb_over]),

        Node(package='minicar_control', executable='lane_follow_controller.py',
             name='lane_follow_controller', output='screen',
             parameters=[params, v_over]),

        Node(package='minicar_control', executable='wall_follow_controller.py',
             name='wall_follow_controller', output='screen', parameters=[params]),

        # 経路追従。パラメータは control.yaml ではなく planning.yaml 側
        # (プランナと同じ幾何・速度の定義を共有するため)。
        Node(package='minicar_control', executable='path_follow_controller.py',
             name='path_follow_controller', output='screen',
             condition=IfCondition(use_planner), parameters=[plan_params, profile_params, plan_vehicle]),

        # 弧長刻み MPPI (台帳 v2 の唯一の追従器)。behavior.yaml の use_mppi が
        # true のとき BT がこれを選び、不健全時は path_follow に縮退する。
        # パラメータは path_follow と同じく planning.yaml 側。
        Node(package='minicar_control', executable='mppi_controller.py',
             name='mppi_controller', output='screen',
             condition=IfCondition(use_planner), parameters=[plan_params, profile_params, plan_vehicle, v_over, onc_over]),

        Node(package='minicar_control', executable='recovery_controller.py',
             name='recovery_controller', output='screen', parameters=[params, ctrl_vehicle]),
        Node(package='minicar_control', executable='turnaround_controller.py',
             name='turnaround_controller', output='screen', parameters=[params]),

        Node(package='minicar_control', executable='overtake_controller.py',
             name='overtake_controller', output='screen',
             condition=IfCondition(use_opponent), parameters=[params, ctrl_vehicle]),

        Node(package='minicar_control', executable='parking_controller.py',
             name='parking_controller', output='screen',
             condition=IfCondition(use_parking), parameters=[params]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_parking', default_value='true'),
        DeclareLaunchArgument('use_opponent', default_value='true',
                              description='他車追い越しコントローラを起動する (決勝)'),
        DeclareLaunchArgument('use_planner', default_value='true',
                              description='ローカルプランナの経路を追従する '
                                          'path_follow_controller を起動する'),
        DeclareLaunchArgument('vehicle', default_value='m05', description='車両 m05|tt02'),
        DeclareLaunchArgument('profile', default_value='safe',
                              description='予選構成 safe|attack (planning_<profile>.yaml を重ねる)'),
        DeclareLaunchArgument('ff_gain', default_value='',
                              description='見込みのスロットル = ff_offset + 速度 * ff_gain (空なら control.yaml の値)'),
        DeclareLaunchArgument('ff_offset', default_value=''),
        # 速度制御のゲイン (空なら control.yaml の値)。control.yaml の 0.35 / 0.55 は見込み 0.45/(m/s) の車向けで、
        # 実機の ESC (0.10/(m/s)) には約 4.5 倍強い (2026-10-11: ヘアピンで目標 1.1 に対し 1.9 m/s まで出た)
        DeclareLaunchArgument('speed_kp', default_value=''),
        DeclareLaunchArgument('speed_kp_brake', default_value=''),
        DeclareLaunchArgument('speed_ki', default_value=''),
        DeclareLaunchArgument('v_max', default_value='',
                              description='速度上限 [m/s] の一括上書き。空なら yaml のまま '
                                          '(cmd_arbiter.max_speed_mps と各追従器の v_max)'),
        OpaqueFunction(function=_nodes),
    ])
