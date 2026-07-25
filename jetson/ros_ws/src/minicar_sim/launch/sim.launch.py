#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
実車なしでスタック全体を動かす検証用の起動ファイル。

vehicle_sim が肩代わりするもの:
  minicar_hw           (Arduino ブリッジ, カメラ)
  minicar_localization (IMU, オドメトリ)
  lane_detector / arrow_detector / parking_detector

そのまま実物を使うもの:
  surface_estimator, zone_estimator   … 推定ロジックを検証したいため
  minicar_control 一式                … 制御を検証したいため
  minicar_behavior 一式               … BT を検証したいため

可視化:
  sim_viz … コース・自車・他車・センサー光線・コリドーを MarkerArray で publish
  rviz2   … sim.rviz 設定で表示 (rviz:=false で無効化)

  ros2 launch minicar_sim sim.launch.py mode:=final spawn_opponent:=true
  ros2 topic pub -1 /run std_msgs/Bool "data: true"
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_pkg = get_package_share_directory('minicar_sim')
    perc_pkg = get_package_share_directory('minicar_perception')
    ctrl_pkg = get_package_share_directory('minicar_control')
    beh_pkg = get_package_share_directory('minicar_behavior')

    sim_params = os.path.join(sim_pkg, 'config', 'sim.yaml')
    perc_params = os.path.join(perc_pkg, 'config', 'perception.yaml')
    ctrl_params = os.path.join(ctrl_pkg, 'config', 'control.yaml')
    beh_params = os.path.join(beh_pkg, 'config', 'behavior.yaml')

    mode = LaunchConfiguration('mode')
    stuck_at = LaunchConfiguration('inject_stuck_at_s')
    spawn_opponent = LaunchConfiguration('spawn_opponent')
    use_rviz = LaunchConfiguration('rviz')
    use_shortcut = LaunchConfiguration('use_shortcut')

    rviz_cfg = os.path.join(sim_pkg, 'rviz', 'sim.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='qualify'),
        DeclareLaunchArgument('inject_stuck_at_s', default_value='-1.0',
                              description='指定秒でスタックを注入して脱出動作を検証'),
        DeclareLaunchArgument('spawn_opponent', default_value='false',
                              description='前を走る仮想他車を配置して追い越しを検証'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz2 を起動して可視化する'),
        DeclareLaunchArgument('use_shortcut', default_value='true',
                              description='true=②坂道ショートカット経由 (③ライトかく乱を通らない, 28.3m) / '
                                          'false=外周経路 (③を通る, 38.1m)'),

        Node(package='minicar_sim', executable='vehicle_sim.py',
             name='vehicle_sim', output='screen',
             parameters=[sim_params, {'inject_stuck_at_s': stuck_at,
                                      'spawn_opponent': spawn_opponent,
                                      'use_shortcut': use_shortcut}]),

        # RViz2 用の可視化マーカー
        Node(package='minicar_sim', executable='sim_viz.py',
             name='sim_viz', output='screen',
             parameters=[sim_params, {'use_shortcut': use_shortcut}]),

        # RViz2 本体 (rviz:=false で無効化)
        Node(package='rviz2', executable='rviz2', name='rviz2',
             output='screen', arguments=['-d', rviz_cfg],
             condition=IfCondition(use_rviz)),

        # 推定ロジックは本物を動かす
        Node(package='minicar_perception', executable='surface_estimator.py',
             name='surface_estimator', output='screen', parameters=[perc_params]),
        Node(package='minicar_perception', executable='zone_estimator.py',
             name='zone_estimator', output='screen', parameters=[perc_params]),

        # 制御は本物
        Node(package='minicar_control', executable='cmd_arbiter.py',
             name='cmd_arbiter', output='screen', parameters=[ctrl_params]),
        Node(package='minicar_control', executable='lane_follow_controller.py',
             name='lane_follow_controller', output='screen', parameters=[ctrl_params]),
        Node(package='minicar_control', executable='wall_follow_controller.py',
             name='wall_follow_controller', output='screen', parameters=[ctrl_params]),
        Node(package='minicar_control', executable='recovery_controller.py',
             name='recovery_controller', output='screen', parameters=[ctrl_params]),
        Node(package='minicar_control', executable='overtake_controller.py',
             name='overtake_controller', output='screen', parameters=[ctrl_params]),

        # 周回カウンタも本物。ただし 1 周長はシミュレータのコースに合わせる
        # (既定=ショートカット経路 28.3m。use_shortcut:=false なら 38.1m なので
        #  そのときは lap_length_m も手で 38.1 に変えること)
        Node(package='minicar_localization', executable='lap_counter.py',
             name='lap_counter', output='screen',
             parameters=[os.path.join(
                 get_package_share_directory('minicar_localization'),
                 'config', 'localization.yaml'),
                 {'lap_length_m': 28.3}]),

        # 意思決定は本物
        Node(package='minicar_behavior', executable='race_manager.py',
             name='race_manager', output='screen',
             parameters=[beh_params, {'mode': mode}]),
        Node(package='minicar_behavior', executable='behavior_tree_node.py',
             name='behavior_tree_node', output='screen', parameters=[beh_params]),
    ])
