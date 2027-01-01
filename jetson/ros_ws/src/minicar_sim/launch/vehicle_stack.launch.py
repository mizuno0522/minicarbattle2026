#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sim で検証する車両スタック (実車で Jetson に載るもの) だけを起動する。

分割構成 (PC = シミュレータ / Jetson = 車両スタック、Ethernet 直結) の Jetson 側:

  [PC]     ros2 launch minicar_sim sim_host.launch.py
  [Jetson] ros2 launch minicar_sim vehicle_stack.launch.py
  [どちらか] ros2 topic pub -1 /run std_msgs/Bool "data: true"

vehicle_sim (PC) が肩代わりするもの:
  minicar_hw           (Arduino ブリッジ, カメラ)
  minicar_localization (IMU, オドメトリ)

ここで動かす本物:
  arrow_detector / lane_detector (use_camera 時)
  fusion・planning・MPPI・幅ゲート
  surface_estimator, zone_estimator
  minicar_control 一式, lap_counter, race_manager, BT

★ use_camera / camera_lane / use_shortcut は sim_host.launch.py 側と
   同じ値を渡すこと。
★ 鮮度判定 (max_age_map_s 0.20 など) はメッセージの stamp と自機の時計を
   比べるので、PC と Jetson の時計を chrony で合わせてから起動すること
   (docs/sim_split.md)。
"""

import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# BLAS / OpenMP のスレッド並列を 1 に落とす (未設定の時だけ。起動する全ノードに継承される)。
# openblas-pthread は小さな行列でもコア数ぶんのスレッドでスピン待ちする。単体試験 (2026-09-19):
# 同居する numpy プロセス 5 本がマルチスレッドだと MPPI の solve p95 は 5 → 56 ms、1 スレッドなら 6 ms。
# いまのスタックは大きな行列を回していないので実走行での差は小さい (p95 13.7 → 12.9 ms) が、
# 後から重い numpy ノードを足した時に制御周期を巻き添えにしないための保険。
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_v, '1')


def generate_launch_description():
    sim_pkg = get_package_share_directory('minicar_sim')
    perc_pkg = get_package_share_directory('minicar_perception')
    ctrl_pkg = get_package_share_directory('minicar_control')
    beh_pkg = get_package_share_directory('minicar_behavior')

    sim_params = os.path.join(sim_pkg, 'config', 'sim.yaml')
    perc_params = os.path.join(perc_pkg, 'config', 'perception.yaml')
    ctrl_params = os.path.join(ctrl_pkg, 'config', 'control.yaml')
    beh_params = os.path.join(beh_pkg, 'config', 'behavior.yaml')
    plan_params = os.path.join(
        get_package_share_directory('minicar_planning'), 'config', 'planning.yaml')
    # 予選構成の二本立て (v2.19): planning.yaml の上に profile の差分を重ねる。
    # profile:=safe|attack → config/planning_<profile>.yaml (後の方が勝つ)
    profile_params = PathJoinSubstitution([
        get_package_share_directory('minicar_planning'), 'config',
        ['planning_', LaunchConfiguration('profile'), '.yaml']])
    control_profile_params = PathJoinSubstitution([
        ctrl_pkg, 'config', ['control_', LaunchConfiguration('profile'), '.yaml']])
    # 車両の切替 (2026-09-27): vehicle:=m05|tt02 → 各 config/vehicle_<vehicle>.yaml を profile の後に重ねる
    veh = LaunchConfiguration('vehicle')
    plan_vehicle = PathJoinSubstitution([os.path.dirname(plan_params), ['vehicle_', veh, '.yaml']])
    ctrl_vehicle = PathJoinSubstitution([os.path.dirname(ctrl_params), ['vehicle_', veh, '.yaml']])
    perc_vehicle = PathJoinSubstitution([os.path.dirname(perc_params), ['vehicle_', veh, '.yaml']])
    fusion_profile_params = PathJoinSubstitution([
        get_package_share_directory('minicar_fusion'), 'config',
        ['fusion_', LaunchConfiguration('profile'), '.yaml']])
    fusion_params = os.path.join(
        get_package_share_directory('minicar_fusion'), 'config', 'fusion.yaml')

    # 合成カメラの焦点距離は sim.yaml の画角から導く (定義元を 1 つにする)。
    # arrow_detector の距離推定はこの値に直結するのでハードコードしない。
    with open(sim_params, 'r') as f:
        _cam = yaml.safe_load(f)['vehicle_sim']['ros__parameters']
    focal_px = ((_cam['cam_width'] / 2.0)
                / math.tan(math.radians(_cam['cam_fov_deg']) / 2.0))

    mode = LaunchConfiguration('mode')
    qualify_laps = LaunchConfiguration('qualify_laps')
    use_shortcut = LaunchConfiguration('use_shortcut')
    use_camera = LaunchConfiguration('use_camera')
    camera_lane = LaunchConfiguration('camera_lane')
    use_fusion = LaunchConfiguration('fusion')

    def cam_topic(name):
        # 予選 (mode:=qualify) ではカメラはデバッグ用で走行に使わない (race.launch と同じ扱い)。
        # 検出器の出力を /camera_debug/ へ逃がす
        return PythonExpression(["'/camera_debug", name, "' if '", mode, "' == 'qualify' else '", name, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='qualify'),
        DeclareLaunchArgument('start_lane', default_value='1',
                              description='スタート位置の番号 1/2/3 (決勝の駐車枠 P1/P2/P3)。race.launch と同じ'),
        DeclareLaunchArgument('vehicle', default_value='m05',
                              description='車両 m05|tt02 (config/vehicle_<vehicle>.yaml を profile の後に重ねる)'),
        DeclareLaunchArgument('rear_diag_angle_deg', default_value='35.0',
                              description='後ろの斜めの ToF の向き (真後ろから外へ [度]、復帰の後退で使う)'),
        DeclareLaunchArgument('profile', default_value='safe',
                              description='予選構成 safe|attack (config/planning_<profile>.yaml を重ねる)'),
        DeclareLaunchArgument('use_mppi', default_value='',
                              description='追従器 (true=MPPI / false=Pure Pursuit)。'
                                          '空なら behavior.yaml の値 (race.launch.py と同じ)'),
        DeclareLaunchArgument('qualify_laps', default_value='3',
                              description='予選モードの周回数 (検証で 6 等に増やせる)'),
        DeclareLaunchArgument('opponent_cam', default_value='false',
                              description='true=カメラの他車検出 (opponent_detector) を起動し /camera_debug/opponent_info へ出す '
                                          '(検証用。MPPI には渡さない。実機の race.launch は /opponent_info で MPPI に渡す)'),
        DeclareLaunchArgument('final_duration_s', default_value='180.0',
                              description='決勝の走行時間 [s] (検証で短くして駐車のフェーズを早く試す)'),
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='true=合成カメラ配信＋本物のarrow_detector等をsim内で検証'),
        DeclareLaunchArgument('fusion', default_value='true',
                              description='true=センサフュージョン＋経路計画を動かす '
                                          '(false=反応制御だけの従来構成)'),
        DeclareLaunchArgument('camera_lane', default_value='off',
                              description='合成カメラ時の lane_detector の扱い: '
                                          'compare=/lane_info_cam に出して真値と比較 / '
                                          'drive=/lane_info を明け渡して画像処理で走る / '
                                          'off=起動しない (既定)'),
        DeclareLaunchArgument('truth_topics', default_value='false',
                              description='false=実機と同じく imu_filter_node・odometry_node で自己位置を推定する '
                                          '(sim_host の truth_topics と揃えること)'),
        DeclareLaunchArgument('start_offset_m', default_value='0.0',
                              description='スタート位置 (コース中心線の弧長)。odometry_node の初期位置になる'),
        DeclareLaunchArgument('start_lateral_m', default_value='0.0',
                              description='スタート位置の横ずれ (左が正)'),
        OpaqueFunction(function=_localization),
        DeclareLaunchArgument('v_max', default_value='',
                              description='速度上限 [m/s] の一括上書き (race.launch と同じ。空なら yaml のまま)'),
        DeclareLaunchArgument('use_mag', default_value='true',
                              description='false で地磁気を向きの補正に使わない (実機の既定は false)'),
        DeclareLaunchArgument('wheel_sensor', default_value='ideal', description='sim_host の wheel_sensor と揃えること'),
        DeclareLaunchArgument('rpm_model', default_value='false',
                              description='true で RPM センサなしの実機と同じ融合の設定 (stall_flag・zero_wheel_stop_s 1.0)。'
                                          'sim_host の rpm_model と揃えること'),
        DeclareLaunchArgument('use_accel_speed', default_value='true'),
        DeclareLaunchArgument('reloc_enable', default_value='true'),
        DeclareLaunchArgument('ff_gain', default_value='',
                              description='速度制御の見込みのスロットル = ff_offset + 速度 * ff_gain (空なら control.yaml の値)'),
        DeclareLaunchArgument('ff_offset', default_value=''),
        DeclareLaunchArgument('traction_control', default_value='',
                              description='cmd_arbiter のトラクション制御 (空なら control.yaml の値)。RPM なしでは滑り率が見積もりになる'),
DeclareLaunchArgument('route_name', default_value='',
                              description='参照線の名前 (route.yaml のキー、例 outer_u)。空なら use_shortcut から shortcut / outer'),
        # 実機の race.launch.py が sensor_fusion へ渡している値 (空なら fusion.yaml のまま)
        DeclareLaunchArgument('map_wall_tol_m', default_value=''),
        DeclareLaunchArgument('match_front_far_m', default_value=''),
        DeclareLaunchArgument('match_along_min_gain', default_value=''),
        DeclareLaunchArgument('match_along_search_m', default_value=''),
        DeclareLaunchArgument('front_along_gain', default_value=''),
        DeclareLaunchArgument('wheel_scale_learn_gain', default_value=''),
        DeclareLaunchArgument('obs_spin_max_s', default_value=''),
        DeclareLaunchArgument('obs_min_ratio_nowheel', default_value=''),
        DeclareLaunchArgument('obs_match_gain', default_value=''),
        DeclareLaunchArgument('steer_tau_s', default_value='', description='MPPI が見込む舵の遅れ [s]。空なら車両の yaml。m05real は 0.22 のまま使う (0.12 にすると、全ノードをつないだ sim で近道の壁に当たった。12/31)'),
        DeclareLaunchArgument('final_cars', default_value='false', description='決勝用: 他の車を避ける・近道がふさがっていたら外周へ・向かってくる車を A1M8 で見つける (12/31、実車は未走行)'),
        DeclareLaunchArgument('line_sight', default_value='false', description='前方の空きを車の正面ではなく走る線に沿って見る (位置が確かな間だけ。12/31、実車は未走行)'),
        DeclareLaunchArgument('grid_motion_comp', default_value='false', description='LiDAR の点を測った時の車の位置から今の位置へずらす (12/31、実車は未走行)'),
        DeclareLaunchArgument('pose_speed_err', default_value='', description='速さの見積もりの誤差 (回転センサなし 0.25、後輪センサは実測値。27/1/2 に見直し)'),
        DeclareLaunchArgument('pose_min_gain', default_value='', description='前後の決まりやすさの合格点。これ未満の照合では、位置を確かめたことにしない (27/1/2)'),
        DeclareLaunchArgument('pose_view_bad_ratio', default_value='', description='前の景色 (±40 度) が地図と違う線の割合。超えたら位置が怪しい。0 = 使わない (27/1/2)'),
        DeclareLaunchArgument('pose_view_tol_m', default_value='', description='地図と「違う」と数える差 [m] (27/1/2)'),
        DeclareLaunchArgument('scan_latency_s', default_value=''),
        DeclareLaunchArgument('health_age_grace_s', default_value='0.17',
                              description='A1M8 は次のスキャンまで 0.14 s 空くので、そのぶんは古いとみなさない (race.launch.py と同じ)'),
        DeclareLaunchArgument('scan_deskew', default_value='true',
                              description='A1M8 の 1 周ぶんの歪みを直す /scan_a1 → /scan。別に起動するときだけ false'),
        Node(package='minicar_fusion', executable='scan_deskew.py', name='scan_deskew', output='screen',
             condition=IfCondition(LaunchConfiguration('scan_deskew'))),
        DeclareLaunchArgument('stall_check', default_value=''),
        DeclareLaunchArgument('wheel_speed_window_s', default_value=''),
        DeclareLaunchArgument('route_file', default_value='',
                              description='参照線のファイル (minicar_planning/config)。空なら planning.yaml / profile の値'),
        DeclareLaunchArgument('lap_length_m', default_value='28.3',
                              description='1 周の長さ (use_shortcut:=false なら 38.1)'),
        DeclareLaunchArgument('use_shortcut', default_value='true',
                              description='true=②坂道ショートカット経由 (③ライトかく乱を通らない, 28.3m) / '
                                          'false=外周経路 (③を通る, 38.1m)'),

        # 合成カメラ使用時は本物の arrow_detector を回してカメラ経路を検証する。
        # focal_px は sim.yaml の画角から計算した合成カメラの実焦点距離。
        # 実機では camera_info / キャリブレーション値に置き換えること。
        Node(package='minicar_perception', executable='arrow_detector.py',
             name='arrow_detector', output='screen',
             parameters=[perc_params, {'focal_px': focal_px}],
             remappings=[('/arrow_sign', cam_topic('/arrow_sign'))],
             condition=IfCondition(use_camera)),

        # カメラの他車検出 (検証用、✎ 2026-10-01)。出力は /camera_debug/ へ逃がし、MPPI の走りには入れない
        Node(package='minicar_perception', executable='opponent_detector.py',
             name='opponent_detector', output='screen',
             parameters=[perc_params, {'bev_file': 'bev_sim.yaml', 'debug_view': False}],
             remappings=[('/opponent_info', '/camera_debug/opponent_info')],
             condition=IfCondition(PythonExpression(
                 ["'", use_camera, "' == 'true' and '", LaunchConfiguration('opponent_cam'), "' == 'true'"]))),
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
             # 対地速度はモードに依らず走行に使わない (race.launch と同じ)
             remappings=[('/lane_info', cam_topic('/lane_info')),
                         ('/perception/ground_speed', '/camera_debug/perception/ground_speed')],
             condition=IfCondition(PythonExpression(
                 ["'", use_camera, "' == 'true' and '",
                  camera_lane, "' == 'drive'"]))),

        # センサフュージョン (RPM+IMU+地磁気 の姿勢EKF / 測距+カメラの占有格子)
        # と、その格子の上で経路を引くローカルプランナ。
        # fusion:=false で両方止め、反応制御だけの構成に戻せる (A/B 用)。
        # sensor_fusion / local_planner / mppi / cmd_arbiter / lane_follow は _tunable_nodes
        # (実機の race.launch.py と同じ切替 v_max・use_mag・rpm_model を受けるため)
        OpaqueFunction(function=_tunable_nodes),
        # 大域走路 (ルート) の参照。分岐でどちらへ行くか / 逆走していないかは
        # ローカルな見えだけでは決まらないので、コース図から起こしたルートと
        # 推測航法の自己位置から「この先どちらへ進むべきか」を配信する。
        # route_guide も _tunable_nodes (route_file の切替を受ける)
        Node(package='minicar_control', executable='path_follow_controller.py',
             name='path_follow_controller', output='screen',
             parameters=[plan_params, profile_params, plan_vehicle],
             condition=IfCondition(use_fusion)),
        # 弧長刻み MPPI (台帳 v2 の唯一の追従器)。behavior.yaml の use_mppi が
        # true のとき BT がこれを選び、不健全時は path_follow に縮退する。
        # 判断層: 幅ゲート。決勝 (MODE_FINAL) のみ着手し、横オフセット 1 本を
        # /overtake/offset で MPPI へ渡す。
        Node(package='minicar_planning', executable='overtake_gate.py',
             name='overtake_gate', output='screen',
             parameters=[plan_params, profile_params, plan_vehicle],
             condition=IfCondition(use_fusion)),

        # 推定ロジックは本物を動かす
        Node(package='minicar_perception', executable='surface_estimator.py',
             name='surface_estimator', output='screen', parameters=[perc_params]),
        Node(package='minicar_perception', executable='zone_estimator.py',
             name='zone_estimator', output='screen', parameters=[perc_params, perc_vehicle],
             remappings=[('/camera/brightness', cam_topic('/camera/brightness'))]),

        # 制御は本物
        Node(package='minicar_control', executable='wall_follow_controller.py',
             name='wall_follow_controller', output='screen', parameters=[ctrl_params]),
        Node(package='minicar_control', executable='recovery_controller.py',
             name='recovery_controller', output='screen',
             parameters=[ctrl_params, ctrl_vehicle, {'rear_diag_angle_deg': ParameterValue(
                 LaunchConfiguration('rear_diag_angle_deg'), value_type=float)}]),
        Node(package='minicar_control', executable='turnaround_controller.py',
             name='turnaround_controller', output='screen', parameters=[ctrl_params]),
        Node(package='minicar_control', executable='overtake_controller.py',
             name='overtake_controller', output='screen', parameters=[ctrl_params, ctrl_vehicle]),
        # ⑧駐車 (決勝のみ)。race.launch と同じく起動する (2026-09-28 まで sim では起動しておらず、
        # 駐車に入ると指令を出すノードが無いまま止まっていた)。地図と自己位置でバック駐車するので
        # parking_detector (カメラ) は要らない
        Node(package='minicar_control', executable='parking_controller.py',
             name='parking_controller', output='screen', parameters=[ctrl_params]),

        # 周回カウンタも本物。ただし 1 周長はシミュレータのコースに合わせる
        # (既定=ショートカット経路 28.3m。use_shortcut:=false なら 38.1m なので
        #  そのときは lap_length_m も手で 38.1 に変えること)
        Node(package='minicar_localization', executable='lap_counter.py',
             name='lap_counter', output='screen',
             parameters=[os.path.join(
                 get_package_share_directory('minicar_localization'),
                 'config', 'localization.yaml'),
                 {'lap_length_m': ParameterValue(
                     LaunchConfiguration('lap_length_m'), value_type=float)}]),

        # 意思決定は本物
        Node(package='minicar_behavior', executable='race_manager.py',
             name='race_manager', output='screen',
             parameters=[beh_params, {'mode': mode,
                                      'start_lane': ParameterValue(
                                          LaunchConfiguration('start_lane'), value_type=int),
                                      'qualify_laps': ParameterValue(
                                          qualify_laps, value_type=int),
                                      'final_duration_s': ParameterValue(
                                          LaunchConfiguration('final_duration_s'), value_type=float)}]),
        OpaqueFunction(function=_bt_node),
    ])


def _tunable_nodes(context):
    """実機の race.launch.py の切替 (v_max / use_mag / rpm_model / use_accel_speed / reloc_enable) を受けるノード。

    引数が既定のままなら、これまでの sim と同じパラメータで起動する。
    """
    cfg = context.launch_configurations
    share = get_package_share_directory
    prof = cfg.get('profile', 'safe').strip() or 'safe'
    veh = cfg.get('vehicle', 'm05').strip() or 'm05'
    plan_dir = os.path.join(share('minicar_planning'), 'config')
    ctrl_dir = os.path.join(share('minicar_control'), 'config')
    fus_dir = os.path.join(share('minicar_fusion'), 'config')
    plan = [os.path.join(plan_dir, 'planning.yaml'), os.path.join(plan_dir, f'planning_{prof}.yaml'),
            os.path.join(plan_dir, f'vehicle_{veh}.yaml')]
    ctrl_params = os.path.join(ctrl_dir, 'control.yaml')

    def flag(name, default):
        return cfg.get(name, default).strip().lower() in ('true', '1', 'yes')

    v = cfg.get('v_max', '').strip()
    v_over = {'v_max': float(v)} if v else {}
    plan_over = {'v_max': float(v), 'v_max_straight': float(v)} if v else {}
    arb_over = {'max_speed_mps': float(v)} if v else {}
    for arg, name in (('ff_gain', 'throttle_ff_gain'), ('ff_offset', 'throttle_ff_offset')):
        if cfg.get(arg, '').strip():
            arb_over[name] = float(cfg[arg])
    if cfg.get('traction_control', '').strip():
        arb_over['traction_control'] = flag('traction_control', 'true')
    rf = cfg.get('route_file', '').strip()      # 空なら planning.yaml / profile の値
    rpm_model = flag('rpm_model', 'false')
    rear_ir = cfg.get('wheel_sensor', '').strip() == 'rear_ir'
    fus_over = {'use_magnetometer': flag('use_mag', 'true'),
                'use_accel_speed': flag('use_accel_speed', 'true'),
                'reloc_enable': flag('reloc_enable', 'true'),
                'stall_flag': rpm_model,
                # RViz2 の車・点群・格子を LiDAR で直した位置に描く (odometry_node の積算だけだと走るほど壁とずれて見える)
                'publish_tf': not flag('truth_topics', 'false'),
                'zero_wheel_stop_s': 1.0 if rpm_model or rear_ir else 0.0}
    for arg in ('map_wall_tol_m', 'scan_latency_s', 'health_age_grace_s', 'wheel_speed_window_s', 'match_front_far_m', 'match_along_min_gain', 'match_along_search_m', 'front_along_gain', 'wheel_scale_learn_gain', 'obs_spin_max_s', 'obs_min_ratio_nowheel', 'obs_match_gain', 'pose_speed_err', 'pose_min_gain', 'pose_view_bad_ratio', 'pose_view_tol_m'):
        if cfg.get(arg, '').strip():
            fus_over[arg] = float(cfg[arg])
    if cfg.get('stall_check', '').strip():
        fus_over['stall_check'] = flag('stall_check', 'false')
    # 12/31: 線に沿った見通し (race.launch.py と同じ組み合わせ)
    ls = flag('line_sight', 'false')
    fc = flag('final_cars', 'false')
    fus_over['grid_motion_comp'] = flag('grid_motion_comp', 'false') or fc
    fus_over['oncoming_detect'] = fc
    if ls:
        fus_over['match_rate_hz'] = 8.0
    fus_over['pose_confirm'] = ls
    ls_over, far_over = {}, {}
    if ls:
        with open(os.path.join(fus_dir, 'fusion.yaml'), 'r') as f:
            fp = yaml.safe_load(f)['sensor_fusion']['ros__parameters']
        ls_over = {k: float(fp.get(k, 0.0)) for k in ('lidar_mount_x_m', 'lidar_mount_y_m', 'lidar_mount_yaw_rad')}
        ls_over['line_sight'] = True
        arb_over['front_line_limit'] = True
        far_over = {'far_preview_m': 4.2}
    if cfg.get('steer_tau_s', '').strip():
        ls_over['steer_tau_s'] = float(cfg['steer_tau_s'])
    if fc:
        ls_over.update({'avoid_enable': True, 'avoid_static_no_pass_boxes': '2.5,4.6,5.0,6.2', 'onc_from_fusion': True})
        if cfg.get('route_name', '').strip() == 'next_near':
            far_over['opening_outer'] = 'next_outer'
    # 実機の control.launch.py と同じ: 車両の上書き (vehicle_<vehicle>.yaml) を cmd_arbiter にも重ね、
    # 予選 (単独走行) では「向かってくる車」の判定を切る
    ctrl_vehicle = os.path.join(ctrl_dir, f'vehicle_{veh}.yaml')
    onc_over = {'onc_enable': False} if cfg.get('mode', '').strip() == 'qualify' else {}
    route_name = cfg.get('route_name', '').strip() or ('shortcut' if flag('use_shortcut', 'true') else 'outer')
    # 線ごとの値 (control / planning.launch.py と同じ)
    line = ([os.path.join(get_package_share_directory('minicar_planning'), 'config', 'line_next_near.yaml')]
            if route_name == 'next_near' else [])
    nodes = [
        Node(package='minicar_control', executable='cmd_arbiter.py',
             name='cmd_arbiter', output='screen',
             parameters=[ctrl_params, os.path.join(ctrl_dir, f'control_{prof}.yaml'), ctrl_vehicle, arb_over]),
        Node(package='minicar_control', executable='lane_follow_controller.py',
             name='lane_follow_controller', output='screen', parameters=[ctrl_params, v_over]),
    ]
    if flag('fusion', 'true'):
        nodes += [
            Node(package='minicar_fusion', executable='sensor_fusion.py',
                 name='sensor_fusion', output='screen',
                 parameters=[os.path.join(fus_dir, 'fusion.yaml'),
                             os.path.join(fus_dir, f'fusion_{prof}.yaml'), fus_over]),
            Node(package='minicar_planning', executable='route_guide.py',
                 name='route_guide', output='screen',
                 parameters=plan + line + [{'route_name': route_name},
                                    {'route_file': rf} if rf else {}, far_over]),
            Node(package='minicar_planning', executable='local_planner.py',
                 name='local_planner', output='screen', parameters=plan + [plan_over]),
            Node(package='minicar_control', executable='mppi_controller.py',
                 name='mppi_controller', output='screen', parameters=plan + line + [v_over, onc_over, ls_over]),
        ]
    return nodes


def _localization(context):
    """実機と同じ自己位置の経路: /imu/data_raw → imu_filter_node → /imu/yaw 等、
    車輪距離＋IMU → odometry_node → /odom・/distance・TF。

    初期位置はスタート位置 (実機でも車はスタートラインの決まった位置に置く) で、
    走行中の真値は使わない。sim の真値は /sim/odom_truth (採点・表示専用)。
    """
    cfg = context.launch_configurations      # 宣言の順番に依らず、無ければ既定値
    if cfg.get('truth_topics', 'false').lower() == 'true':
        return []                     # 従来どおり vehicle_sim が真値を出す
    import sys
    from ament_index_python.packages import get_package_prefix
    sys.path.insert(0, os.path.join(get_package_prefix('minicar_sim'), 'lib', 'minicar_sim'))
    import course as course_mod
    shortcut = cfg.get('use_shortcut', 'true').lower() == 'true'
    c = course_mod.default_course(use_shortcut=shortcut)
    cen, cum = c.center, c.cum_len
    s0 = float(cfg.get('start_offset_m', '0.0')) % c.total_length
    i = 0
    while i < len(cum) - 2 and cum[i + 1] <= s0:
        i += 1
    f = (s0 - cum[i]) / max(1e-9, cum[i + 1] - cum[i])
    x = float(cen[i][0] + f * (cen[i + 1][0] - cen[i][0]))
    y = float(cen[i][1] + f * (cen[i + 1][1] - cen[i][1]))
    yaw = math.atan2(cen[i + 1][1] - cen[i][1], cen[i + 1][0] - cen[i][0])
    lat = float(cfg.get('start_lateral_m', '0.0'))
    x -= lat * math.sin(yaw)
    y += lat * math.cos(yaw)
    loc_params = os.path.join(get_package_share_directory('minicar_localization'),
                              'config', 'localization.yaml')
    return [
        Node(package='minicar_localization', executable='imu_filter_node.py',
             name='imu_filter_node', output='screen', parameters=[loc_params]),
        Node(package='minicar_localization', executable='odometry_node.py',
             name='odometry_node', output='screen',
             parameters=[loc_params, {'start_x': x, 'start_y': y, 'start_yaw': yaw,
                                      'publish_tf': cfg.get('fusion', 'true').strip().lower() not in ('true', '1', 'yes')}]),
    ]


def _bt_node(context):
    """use_mppi:=true/false を与えた時だけ behavior.yaml を上書き (race.launch.py と同じ)。

    benchmark.py の A/B (現行 PP との比較) はこれで yaml を触らずに回せる。
    """
    beh_params = os.path.join(
        get_package_share_directory('minicar_behavior'), 'config', 'behavior.yaml')
    beh_vehicle = os.path.join(os.path.dirname(beh_params),
                               f"vehicle_{context.launch_configurations.get('vehicle', 'm05').strip() or 'm05'}.yaml")
    raw = context.launch_configurations.get('use_mppi', '').strip().lower()
    over = {}
    if raw:
        if raw not in ('true', 'false', '1', '0', 'yes', 'no'):
            raise ValueError(f"use_mppi は true/false で指定してください: {raw!r}")
        over['use_mppi'] = raw in ('true', '1', 'yes')
    return [
        Node(package='minicar_behavior', executable='behavior_tree_node.py',
             name='behavior_tree_node', output='screen',
             parameters=[beh_params, over, beh_vehicle]),
    ]
