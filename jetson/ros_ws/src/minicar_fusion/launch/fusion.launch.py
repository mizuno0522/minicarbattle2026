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
from launch.substitutions import PythonExpression, LaunchConfiguration, PathJoinSubstitution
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
        DeclareLaunchArgument('use_keepout_areas', default_value='true',
                              description='false で ④滑り板などの進入禁止の仮想の壁を置かない (板の上を通る経路 outer_plate 用)'),
        DeclareLaunchArgument('health_age_grace_s',
                              default_value='0.17',
                              description='測距がこの秒数より古いときだけ健全度を下げて減速する。A1M8 は正常でも次のスキャンまで 0.14 s 空くので 0.17'),
        DeclareLaunchArgument('scan_latency_s', default_value='0.0',
                              description='スキャンが姿勢より古いぶん [s] (地図の壁の印だけ補正。実機 0.11)'),
        DeclareLaunchArgument('grid_motion_comp', default_value='false', description='LiDAR の点を測った時の車の位置から今の位置へずらす (12/31、実車は未走行)'),
        DeclareLaunchArgument('pose_confirm', default_value='false', description='位置が怪しいかを、確かめてから進んだ距離で決めて /fusion/pose_sure に出す (12/31)'),
        DeclareLaunchArgument('pose_speed_err', default_value='0.25', description='速さの見積もりの誤差 (回転センサなし 0.25、後輪センサは実測値。27/1/2 に見直し)'),
        DeclareLaunchArgument('pose_min_gain', default_value='0.001', description='前後の決まりやすさの合格点。これ未満の照合では、位置を確かめたことにしない (27/1/2)'),
        DeclareLaunchArgument('pose_view_bad_ratio', default_value='0.30', description='前の景色 (±40 度) が地図と違う線の割合。超えたら位置が怪しい。0 = 使わない (27/1/2)'),
        DeclareLaunchArgument('pose_view_tol_m', default_value='0.20', description='地図と「違う」と数える差 [m] (27/1/2)'),
        DeclareLaunchArgument('match_rate_hz', default_value='5.0', description='地図照合の回数 [回/秒]。8.0 で A1M8 の 1 回転ごと (12/31)'),
        DeclareLaunchArgument('oncoming_detect', default_value='false', description='向かってくる車を /fusion/oncoming に出す (決勝用、12/31)'),
        DeclareLaunchArgument('match_front_far_m', default_value='0.0'),
        DeclareLaunchArgument('match_along_min_gain', default_value='0.0'),
        DeclareLaunchArgument('front_along_gain', default_value='0.0',
                              description='正面の壁の実測と地図の予測の差で前後を直す率 (11/8、0 = 使わない)'),
        DeclareLaunchArgument('wheel_scale_learn_gain', default_value='0.0',
                              description='LiDAR の前後の直しから車輪速の倍率を学ぶ率 [1/m] (12/27、0 = 学ばない)'),
        DeclareLaunchArgument('match_along_search_m', default_value='0.0',
                              description='照合した姿勢を進行方向へ ±これだけずらしてコストの一意な谷を探す (速さの見積もりのずれで前後が 0.4 m を超えて遅れ・進みしたとき用、11/8)。0 = 使わない'),
        DeclareLaunchArgument('obs_match_gain', default_value='0.3'),
        DeclareLaunchArgument('map_wall_tol_m', default_value='0.12',
                              description='地図の壁からこの距離までの点は壁とみなす (障害物の候補にしない)。'
                                          '速いと壁が進行方向へずれて見える (1.8 m/s で約 0.2 m) ので実機は広げる'),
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
                          'use_keepout_areas': ParameterValue(
                              LaunchConfiguration('use_keepout_areas'), value_type=bool),
                          'health_age_grace_s': ParameterValue(
                              LaunchConfiguration('health_age_grace_s'), value_type=float),
                          'scan_latency_s': ParameterValue(
                              LaunchConfiguration('scan_latency_s'), value_type=float),
                          'grid_motion_comp': ParameterValue(
                              LaunchConfiguration('grid_motion_comp'), value_type=bool),
                          'match_rate_hz': ParameterValue(
                              LaunchConfiguration('match_rate_hz'), value_type=float),
                          'oncoming_detect': ParameterValue(
                              LaunchConfiguration('oncoming_detect'), value_type=bool),
                          'pose_confirm': ParameterValue(
                              LaunchConfiguration('pose_confirm'), value_type=bool),
                          'pose_speed_err': ParameterValue(
                              LaunchConfiguration('pose_speed_err'), value_type=float),
                          'pose_min_gain': ParameterValue(
                              LaunchConfiguration('pose_min_gain'), value_type=float),
                          'pose_view_bad_ratio': ParameterValue(
                              LaunchConfiguration('pose_view_bad_ratio'), value_type=float),
                          'pose_view_tol_m': ParameterValue(
                              LaunchConfiguration('pose_view_tol_m'), value_type=float),
                          'obs_match_gain': ParameterValue(
                              LaunchConfiguration('obs_match_gain'), value_type=float),
                          'match_along_min_gain': ParameterValue(
                              LaunchConfiguration('match_along_min_gain'), value_type=float),
                          'front_along_gain': ParameterValue(
                              LaunchConfiguration('front_along_gain'), value_type=float),
                          'wheel_scale_learn_gain': ParameterValue(
                              LaunchConfiguration('wheel_scale_learn_gain'), value_type=float),
                          'match_along_search_m': ParameterValue(
                              LaunchConfiguration('match_along_search_m'), value_type=float),
                          'match_front_far_m': ParameterValue(
                              LaunchConfiguration('match_front_far_m'), value_type=float),
                          'map_wall_tol_m': ParameterValue(
                              LaunchConfiguration('map_wall_tol_m'), value_type=float),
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
