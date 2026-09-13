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

import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_pkg = get_package_share_directory('minicar_sim')
    perc_pkg = get_package_share_directory('minicar_perception')
    ctrl_pkg = get_package_share_directory('minicar_control')
    beh_pkg = get_package_share_directory('minicar_behavior')

    sim_params = os.path.join(sim_pkg, 'config', 'sim.yaml')
    perc_params = os.path.join(perc_pkg, 'config', 'perception.yaml')
    ctrl_params = os.path.join(ctrl_pkg, 'config', 'control.yaml')
    beh_params = os.path.join(beh_pkg, 'config', 'behavior.yaml')
    fusion_params = os.path.join(
        get_package_share_directory('minicar_fusion'), 'config', 'fusion.yaml')
    plan_params = os.path.join(
        get_package_share_directory('minicar_planning'), 'config', 'planning.yaml')

    # 合成カメラの焦点距離は sim.yaml の画角から導く (定義元を 1 つにする)。
    # arrow_detector の距離推定はこの値に直結するのでハードコードしない。
    with open(sim_params, 'r') as f:
        _cam = yaml.safe_load(f)['vehicle_sim']['ros__parameters']
    focal_px = ((_cam['cam_width'] / 2.0)
                / math.tan(math.radians(_cam['cam_fov_deg']) / 2.0))

    mode = LaunchConfiguration('mode')
    qualify_laps = LaunchConfiguration('qualify_laps')
    stuck_at = LaunchConfiguration('inject_stuck_at_s')
    spawn_opponent = LaunchConfiguration('spawn_opponent')
    use_rviz = LaunchConfiguration('rviz')
    use_viz = LaunchConfiguration('viz')
    use_shortcut = LaunchConfiguration('use_shortcut')
    use_lidar = LaunchConfiguration('use_lidar')
    use_camera = LaunchConfiguration('use_camera')
    arrow_dir = LaunchConfiguration('arrow_dir')
    camera_lane = LaunchConfiguration('camera_lane')
    use_fusion = LaunchConfiguration('fusion')
    narrow_divider = LaunchConfiguration('narrow_divider')

    rviz_cfg = os.path.join(sim_pkg, 'rviz', 'sim.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='qualify'),
        DeclareLaunchArgument('use_mppi', default_value='',
                              description='追従器 (true=MPPI / false=Pure Pursuit)。'
                                          '空なら behavior.yaml の値 (race.launch.py と同じ)'),
        DeclareLaunchArgument('qualify_laps', default_value='3',
                              description='予選モードの周回数 (検証で 6 等に増やせる)'),
        DeclareLaunchArgument('inject_stuck_at_s', default_value='-1.0',
                              description='指定秒でスタックを注入して脱出動作を検証'),
        DeclareLaunchArgument('spawn_opponent', default_value='false',
                              description='前を走る仮想他車を配置して追い越しを検証'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz2 を起動して可視化する'),
        DeclareLaunchArgument('viz', default_value='false',
                              description='RViz2 は起動せず sim_viz だけ動かす '
                                          '(別に立てた RViz へマーカーを送る)'),
        DeclareLaunchArgument('use_lidar', default_value='false',
                              description='true=北陽UST-20LX相当のLiDARで測距(無制限クラス)'),
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='true=合成カメラ配信＋本物のarrow_detector等をsim内で検証'),
        DeclareLaunchArgument('fusion', default_value='true',
                              description='true=センサフュージョン＋経路計画を動かす '
                                          '(false=反応制御だけの従来構成)'),
        DeclareLaunchArgument('camera_lane', default_value='off',
                              description='合成カメラ時の lane_detector の扱い: '
                                          'compare=/lane_info_cam に出して真値と比較 (既定) / '
                                          'drive=/lane_info を明け渡して画像処理で走る / '
                                          'off=起動しない (既定。走行は測距主体で、'
                                          'カメラは⑥矢印・⑧駐車・他車検出に使う)'),
        DeclareLaunchArgument('narrow_divider', default_value='true',
                              description='false=⑤狭い道の中央仕切りを外す '
                                          '(予選ラウンドの条件。矢印は進行方向のみ)'),
        DeclareLaunchArgument('arrow_dir', default_value='random',
                              description='⑥矢印信号の向き: random(既定=決勝仕様) / left / right / center'),
        DeclareLaunchArgument('use_shortcut', default_value='true',
                              description='true=②坂道ショートカット経由 (③ライトかく乱を通らない, 28.3m) / '
                                          'false=外周経路 (③を通る, 38.1m)'),

        Node(package='minicar_sim', executable='vehicle_sim.py',
             name='vehicle_sim', output='screen',
             parameters=[sim_params, {'inject_stuck_at_s': stuck_at,
                                      'spawn_opponent': spawn_opponent,
                                      'use_shortcut': use_shortcut,
                                      'use_lidar': use_lidar,
                                      'use_camera': use_camera,
                                      'arrow_dir': arrow_dir,
                                      'narrow_divider': narrow_divider,
                                      # camera_lane:=drive のときは真値 LaneInfo を止める
                                      'publish_lane': ParameterValue(
                                          PythonExpression(
                                              ["'", camera_lane, "' != 'drive'"]),
                                          value_type=bool)}]),

        # 合成カメラ使用時は本物の arrow_detector を回してカメラ経路を検証する。
        # focal_px は sim.yaml の画角から計算した合成カメラの実焦点距離。
        # 実機では camera_info / キャリブレーション値に置き換えること。
        Node(package='minicar_perception', executable='arrow_detector.py',
             name='arrow_detector', output='screen',
             parameters=[perc_params, {'focal_px': focal_px}],
             condition=IfCondition(use_camera)),

        # 本物の lane_detector。BEV は合成カメラ専用の bev_sim.yaml を使う
        # (minicar_sim/scripts/make_bev_sim.py が sim.yaml から生成)。
        #   compare … /lane_info_cam に出すだけ。走行は vehicle_sim の真値
        #             LaneInfo のままなので、検出器の出来を真値と並べて
        #             安全に比較できる。
        #   drive   … /lane_info を明け渡し、画像処理込みで走らせる。
        #   off     … 起動しない (sim を軽くしたいとき)。
        Node(package='minicar_perception', executable='lane_detector.py',
             name='lane_detector', output='screen',
             parameters=[perc_params, {'bev_file': 'bev_sim.yaml',
                                       'debug_view': False}],
             remappings=[('/lane_info', '/lane_info_cam'),
                         ('/perception/ground_speed',
                          '/perception/ground_speed_cam')],
             condition=IfCondition(PythonExpression(
                 ["'", use_camera, "' == 'true' and '",
                  camera_lane, "' == 'compare'"]))),
        Node(package='minicar_perception', executable='lane_detector.py',
             name='lane_detector', output='screen',
             parameters=[perc_params, {'bev_file': 'bev_sim.yaml',
                                       'debug_view': True}],
             condition=IfCondition(PythonExpression(
                 ["'", use_camera, "' == 'true' and '",
                  camera_lane, "' == 'drive'"]))),

        # RViz2 用の可視化マーカー (見る人がいないときは動かさない)。
        # マーカー生成だけで 1 コアの 37% を使っていて、ベンチマークでは
        # そのぶんシムが実時間から遅れる。viz:=true にすれば RViz を
        # 別に立ち上げている場合でも出せる。
        Node(package='minicar_sim', executable='sim_viz.py',
             name='sim_viz', output='screen',
             parameters=[sim_params, {'use_shortcut': use_shortcut,
                                      'narrow_divider': narrow_divider}],
             condition=IfCondition(PythonExpression(
                 ["'", use_rviz, "' == 'true' or '", use_viz, "' == 'true'"]))),

        # RViz2 本体 (rviz:=false で無効化)
        Node(package='rviz2', executable='rviz2', name='rviz2',
             output='screen', arguments=['-d', rviz_cfg],
             condition=IfCondition(use_rviz)),

        # センサフュージョン (RPM+IMU+地磁気 の姿勢EKF / 測距+カメラの占有格子)
        # と、その格子の上で経路を引くローカルプランナ。
        # fusion:=false で両方止め、反応制御だけの構成に戻せる (A/B 用)。
        Node(package='minicar_fusion', executable='sensor_fusion.py',
             name='sensor_fusion', output='screen',
             parameters=[fusion_params],
             condition=IfCondition(use_fusion)),
        # 大域走路 (ルート) の参照。分岐でどちらへ行くか / 逆走していないかは
        # ローカルな見えだけでは決まらないので、コース図から起こしたルートと
        # 推測航法の自己位置から「この先どちらへ進むべきか」を配信する。
        Node(package='minicar_planning', executable='route_guide.py',
             name='route_guide', output='screen',
             parameters=[plan_params,
                         {'route_name': ParameterValue(
                             PythonExpression(
                                 ["'shortcut' if '", use_shortcut,
                                  "' == 'true' else 'outer'"]),
                             value_type=str)}],
             condition=IfCondition(use_fusion)),
        Node(package='minicar_planning', executable='local_planner.py',
             name='local_planner', output='screen',
             parameters=[plan_params],
             condition=IfCondition(use_fusion)),
        Node(package='minicar_control', executable='path_follow_controller.py',
             name='path_follow_controller', output='screen',
             parameters=[plan_params],
             condition=IfCondition(use_fusion)),
        # 弧長刻み MPPI (台帳 v2 の唯一の追従器)。behavior.yaml の use_mppi が
        # true のとき BT がこれを選び、不健全時は path_follow に縮退する。
        Node(package='minicar_control', executable='mppi_controller.py',
             name='mppi_controller', output='screen',
             parameters=[plan_params],
             condition=IfCondition(use_fusion)),
        # 判断層: 幅ゲート。決勝 (MODE_FINAL) のみ着手し、横オフセット 1 本を
        # /overtake/offset で MPPI へ渡す。
        Node(package='minicar_planning', executable='overtake_gate.py',
             name='overtake_gate', output='screen',
             parameters=[plan_params],
             condition=IfCondition(use_fusion)),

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
             parameters=[beh_params, {'mode': mode,
                                      'qualify_laps': ParameterValue(
                                          qualify_laps, value_type=int)}]),
        OpaqueFunction(function=_bt_node),
    ])


def _bt_node(context):
    """use_mppi:=true/false を与えた時だけ behavior.yaml を上書き (race.launch.py と同じ)。

    benchmark.py の A/B (現行 PP との比較) はこれで yaml を触らずに回せる。
    """
    beh_params = os.path.join(
        get_package_share_directory('minicar_behavior'), 'config', 'behavior.yaml')
    raw = context.launch_configurations.get('use_mppi', '').strip().lower()
    over = {}
    if raw:
        if raw not in ('true', 'false', '1', '0', 'yes', 'no'):
            raise ValueError(f"use_mppi は true/false で指定してください: {raw!r}")
        over['use_mppi'] = raw in ('true', '1', 'yes')
    return [
        Node(package='minicar_behavior', executable='behavior_tree_node.py',
             name='behavior_tree_node', output='screen',
             parameters=[beh_params, over]),
    ]
