#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
本番走行の起動ファイル。これ 1 つで全ノードが立ち上がる。

予選ラウンド (3周タイムアタック):
    ros2 launch minicar_bringup race.launch.py mode:=qualify

決勝ラウンド (3分レース + 駐車チャレンジ):
    ros2 launch minicar_bringup race.launch.py mode:=final start_lane:=2

★ これから作る車のセンサは LiDAR・IMU・後輪センサ (右の後輪の白い帯 6 本を赤外線センサで数える、Nano の D11)。
   rpm_model:=false (既定) で後輪センサを使う。後輪が回っていないのにアクセルが開き続けるときは、アクセルを切る。
   付いていないと走らない (1 本も数えられず、故障とみて止まる)。
   はじめから見積もりだけで走るとき (11/8 までの車と同じ):
    ros2 launch minicar_bringup race.launch.py rpm_model:=true
   どちらでもスロットルの上限は v_max から決める。カメラは use_camera:=true、距離センサは hw_params.yaml の ranges_off。

反応制御だけの従来構成に戻す (フュージョンとプランナを止める。切り分け用):
    ros2 launch minicar_bringup race.launch.py use_fusion:=false

追従器の切替と速度上限 (10/10 試走会の ⑤ 現行構成 (PP) / ⑧ MPPI 低速スモーク):
    ros2 launch minicar_bringup race.launch.py use_mppi:=false          # ⑤ Pure Pursuit
    ros2 launch minicar_bringup race.launch.py use_mppi:=true v_max:=0.6 # ⑧ MPPI 較正前
    どちらも空 (既定) なら behavior.yaml / control.yaml / planning.yaml の値のまま。
    v_max は cmd_arbiter.max_speed_mps を後ろ盾に、lane_follow / mppi /
    local_planner (path_follow の速度源) の v_max もまとめて同じ値にする。

デバッグ録画 (台帳 C5: 予選から カメラ + rosbag で残す。既定で有効):
    ros2 launch minicar_bringup race.launch.py record:=false   # 止めるとき
    bag は ~/bags/<日時>_<mode>/ に出る。画像は /camera/image_raw/compressed
    (JPEG 15 Hz) だけを入れ、生画像 (20 MB/s) と debug_image は除外する。
    S5 走行前チェック「録画有効の実運用状態で 29.5 Hz」はこの既定構成で測る。
    実車 cte p95 (G3(c)) は bag の /route/status と /fusion/odom から出す。

スタート:
    ros2 topic pub -1 /run std_msgs/Bool "data: true"
    (jetson/scripts/start.sh)

停止:
    ros2 topic pub -1 /run std_msgs/Bool "data: false"
    (jetson/scripts/stop.sh)

★ レギュレーション上、走行制御は車載で完結させる必要がある。
   /run はスタート合図として 1 回送るだけにすること。

★ ノード構成は minicar_sim/launch/sim.launch.py と対応させてある。
   sim で検証した構成をそのまま実車で動かすため、どちらかにノードを
   足したらもう一方にも足すこと。
"""

import os
import time
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue


# BLAS / OpenMP のスレッド並列を 1 に落とす (未設定の時だけ。起動する全ノードに継承される)。
# openblas-pthread は小さな行列でもコア数ぶんのスレッドでスピン待ちする。単体試験 (2026-09-19):
# 同居する numpy プロセス 5 本がマルチスレッドだと MPPI の solve p95 は 5 → 56 ms、1 スレッドなら 6 ms。
# いまのスタックは大きな行列を回していないので実走行での差は小さい (p95 13.7 → 12.9 ms) が、
# 後から重い numpy ノードを足した時に制御周期を巻き添えにしないための保険。
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_v, '1')


def generate_launch_description():
    hw = get_package_share_directory('minicar_hw')
    loc = get_package_share_directory('minicar_localization')
    perc = get_package_share_directory('minicar_perception')
    ctrl = get_package_share_directory('minicar_control')
    beh = get_package_share_directory('minicar_behavior')
    fus = get_package_share_directory('minicar_fusion')
    plan = get_package_share_directory('minicar_planning')

    mode = LaunchConfiguration('mode')
    start_lane = LaunchConfiguration('start_lane')
    debug_view = LaunchConfiguration('debug_view')
    serial_port = LaunchConfiguration('serial_port')
    use_parking = LaunchConfiguration('use_parking')
    use_lidar = LaunchConfiguration('use_lidar')
    use_fusion = LaunchConfiguration('use_fusion')
    route_name = LaunchConfiguration('route_name')
    use_mppi = LaunchConfiguration('use_mppi')
    v_max = LaunchConfiguration('v_max')
    record = LaunchConfiguration('record')

    def include(pkg_share, name, args=None, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', name)),
            launch_arguments=(args or {}).items(),
            condition=condition,
        )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='qualify',
                              description='qualify (3周タイムアタック) | final (3分レース)'),
        DeclareLaunchArgument('start_lane', default_value='1',
                              description='スタートレーン 1/2/3 → 駐車枠 P1/P2/P3'),
        DeclareLaunchArgument('reloc_enable', default_value='true',
                              description='false で広域の再位置決めを止める (地図が実物と合わない区間で 1 枠ずれた解へ飛ぶとき)'),
        DeclareLaunchArgument('use_accel_speed', default_value='true',
                              description='false で IMU の加速度を速度の計算に使わない'),
        # ★ 2026-10-10 16:54 の実走 (bag 20261010_165343): 発進 4.4 秒で地磁気が初めて採用され、向きが 1 回で -25 度飛び、
        #    ジャイロの偏りの推定も 0 → 1.4 度/秒へ狂って、止まっていても向きが流れ続けた (MPPI は左へ切り続けて北壁へ)。
        #    走行中の地磁気は方位が 0.2 秒で 150 度振れる (モータの電流とみられる)。その雑音で自動のハードアイアン補正の
        #    「8 方位のうち 6 つが埋まった」が直線 4 秒で成立していた。同じ録画を地磁気なしで再生すると向きはジャイロ・壁と合う。
        #    実機では使わない。使うなら IMU をモータから離し、ハードアイアン補正の成立条件を直してから
        DeclareLaunchArgument('use_mag', default_value='false',
                              description='地磁気を向きの補正に使う (実機の既定は使わない)'),
        DeclareLaunchArgument('rpm_model', default_value='false',
                              description='false (既定): 後輪センサで数える。'
                                          'true: センサを使わず、スロットルから車輪速を見積もる'),
        DeclareLaunchArgument('rpm_model_kind', default_value='lag', description='見積もりの式: lag (2026-10-10〜の一次遅れ) / esc (2026-10-12 の録画から取り出した車の式)'),
        DeclareLaunchArgument('rpm_model_fwd_offset', default_value='0.045', description='見積もりの式の切片 (hw_params と同じ 0.045 が既定。11/7: 実機 10/29 の定常は 12×(thr−0.060))'),
        DeclareLaunchArgument('rpm_model_esc_gain', default_value='0.0', description='esc の見積もりの傾き (0 = 既定 10.5、sim の車と同じにするなら 12.0)'),
        DeclareLaunchArgument('engine_sound', default_value='false',
                              description='787B のエンジン音を鳴らす (PulseAudio の既定の出力 = Bluetooth スピーカー。minicar_hw/engine_sound_node.py)'),
        DeclareLaunchArgument('engine_volume', default_value='1.5', description='音の側の音量 (1.5 = 大音量向け。3 以上は頭打ち)'),
        DeclareLaunchArgument('engine_sink_volume', default_value='70', description='Bluetooth スピーカーの音量 [%]。70 = A106Pro が割れない上限。0 = 変えない'),
        DeclareLaunchArgument('engine_voice', default_value='b787_live', description='b787 / b787_raw / b787_live'),
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='カメラを積んでいる (既定は積んでいない)。false で camera_node と画像の検出器を起動しない'),
        DeclareLaunchArgument('scan_match', default_value='true',
                              description='false で地図照合を切り、車輪+IMU の推測航法だけで走る (切り分け用)'),
        DeclareLaunchArgument('start_x', default_value='',
                              description='スタート位置 x [m] の直接指定 (途中から走らせる時)。空なら start_lane から'),
        DeclareLaunchArgument('start_y', default_value='1.21'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('debug_view', default_value='false',
                              description='知覚のデバッグ画像を publish する'),
        DeclareLaunchArgument('serial_port', default_value='auto'),
        DeclareLaunchArgument('use_parking', default_value='true',
                              description='駐車チャレンジ関連ノードを起動する'),
        DeclareLaunchArgument('use_lidar', default_value='true',
                              description='LiDAR (RPLIDAR A1M8、USB) を使う。いまの実機は距離を見るのがこれだけなので false では走れない'),
        DeclareLaunchArgument('use_fusion', default_value='true',
                              description='センサフュージョン + 経路計画を使う。'
                                          'false で反応制御だけの構成 (切り分け用)'),
        DeclareLaunchArgument('route_name', default_value='shortcut',
                              description='shortcut=②坂道ショートカット経由 / outer=外周'),
        DeclareLaunchArgument('use_mppi', default_value='',
                              description='追従器 (true=MPPI / false=Pure Pursuit)。'
                                          '空なら behavior.yaml の値'),
        DeclareLaunchArgument('vehicle', default_value='m05',
                              description='車両 m05|tt02 (各 config/vehicle_<vehicle>.yaml を重ねる)'),
        DeclareLaunchArgument('profile', default_value='safe',
                              description='予選構成 safe|attack。Q-safe の yaml は触らず planning_<profile>.yaml を重ねる'),
        DeclareLaunchArgument('v_max', default_value='',
                              description='速度上限 [m/s] の一括上書き (例 0.6)。'
                                          '空なら各 yaml の値'),
        # 速度制御の見込みのスロットル = ff_offset + 速度 * ff_gain。空なら control.yaml (0.45・0)。
        # 実機の ESC は v = 10 * (thr - 0.075) (2026-10-10 の床、低速だけの実測) なので、合わせるなら ff_gain:=0.10 ff_offset:=0.075。
        # 既定のままだと 0.4 m/s の目標に 1.05 m/s ぶん、0.6 m/s の目標に 1.95 m/s ぶんのスロットルを見込みで出す
        DeclareLaunchArgument('ff_gain', default_value=''),
        DeclareLaunchArgument('ff_offset', default_value=''),
        DeclareLaunchArgument('speed_kp', default_value=''),
        DeclareLaunchArgument('speed_kp_brake', default_value=''),
        DeclareLaunchArgument('speed_ki', default_value=''),
        DeclareLaunchArgument('map_wall_tol_m', default_value='0.12'),
        DeclareLaunchArgument('obs_match_gain', default_value='0.3', description='照合の前後の補正を速さへ返す率 (11/8: 0 = 位置だけ直す)'),
        DeclareLaunchArgument('match_along_min_gain', default_value='0.0', description='照合で前後が決まらない (通路) とみて横だけ直すコストの増えの下限 [m²] (0 = 使わない)'),
        DeclareLaunchArgument('front_along_gain', default_value='0.0', description='正面の壁で前後を直す率 (11/8: 速さの見積もりのずれ対策、0 = 使わない)'),
        DeclareLaunchArgument('wheel_scale_learn_gain', default_value='0.0', description='LiDAR の前後の直しから車輪速の倍率を学ぶ率 [1/m] (12/27、0 = 学ばない)'),
        DeclareLaunchArgument('match_along_search_m', default_value='0.0', description='照合の前後の広い探索 ±[m] (11/8: 速さの見積もりのずれで U ターン入口を行き過ぎる対策、0 = 使わない)'),
        DeclareLaunchArgument('match_front_far_m', default_value='0.0', description='照合で正面 ±12 度のこれより遠い点を落とす (LiDAR の前下がりで床を壁と取り違える対策、0 = 使わない)'),
        DeclareLaunchArgument('steer_tau_s', default_value='', description='MPPI が見込む舵の遅れ [s]。空なら車両の yaml。m05real は 0.22 のまま使う (0.12 にすると、全ノードをつないだ sim で近道の壁に当たった。12/31)'),
        DeclareLaunchArgument('final_cars', default_value='false', description='決勝用: 他の車を避ける・近道がふさがっていたら外周へ・向かってくる車を A1M8 で見つける (12/31、実車は未走行)'),
        DeclareLaunchArgument('line_sight', default_value='false', description='前方の空きを車の正面ではなく走る線に沿って見る (位置が確かな間だけ。12/31、実車は未走行)'),
        DeclareLaunchArgument('grid_motion_comp', default_value='false', description='LiDAR の点を測った時の車の位置から今の位置へずらす (12/31、実車は未走行)'),
        DeclareLaunchArgument('pose_speed_err', default_value='0.25', description='速さの見積もりの誤差 (回転センサなし 0.25、後輪センサは実測値。27/1/2 に見直し)'),
        DeclareLaunchArgument('pose_min_gain', default_value='0.001', description='前後の決まりやすさの合格点。これ未満の照合では、位置を確かめたことにしない (27/1/2)'),
        DeclareLaunchArgument('pose_view_bad_ratio', default_value='0.30', description='前の景色 (±40 度) が地図と違う線の割合。超えたら位置が怪しい。0 = 使わない (27/1/2)'),
        DeclareLaunchArgument('pose_view_tol_m', default_value='0.20', description='地図と「違う」と数える差 [m] (27/1/2)'),
        DeclareLaunchArgument('scan_latency_s', default_value='0.0'),
        DeclareLaunchArgument('use_keepout_areas', default_value='true'),
        DeclareLaunchArgument('record', default_value='true',
                              description='rosbag でデバッグ録画する (台帳 C5)'),
        DeclareLaunchArgument('bag_dir', default_value='~/bags',
                              description='bag の保存先ディレクトリ'),

        LogInfo(msg=['起動モード: ', mode, ' / スタートレーン: ', start_lane,
                     ' / LiDAR: ', use_lidar, ' / カメラ: ', LaunchConfiguration('use_camera'),
                     ' / 車輪速は見積もりだけ: ', LaunchConfiguration('rpm_model'), ' / フュージョン: ', use_fusion,
                     ' / MPPI: ', use_mppi, '(空=yaml) / v_max: ', v_max,
                     '(空=yaml) / 録画: ', record]),

        include(hw, 'hw.launch.py', {'serial_port': serial_port,
                                     'use_camera': LaunchConfiguration('use_camera'),
                                     'engine_sound': LaunchConfiguration('engine_sound'),
                                     'engine_volume': LaunchConfiguration('engine_volume'),
                                     'engine_sink_volume': LaunchConfiguration('engine_sink_volume'),
                                     'engine_voice': LaunchConfiguration('engine_voice'),
                                     'rpm_model': LaunchConfiguration('rpm_model'),
                                     'rpm_model_kind': LaunchConfiguration('rpm_model_kind'),
                                     'rpm_model_esc_gain': LaunchConfiguration('rpm_model_esc_gain'),
                                     'rpm_model_fwd_offset': LaunchConfiguration('rpm_model_fwd_offset'),
                                     # ✎ 2026-10-29: v_max:=1.0 で起動してもスロットル上限が 0.38 (3 m/s 相当) のままで、融合の速度が
                                     # 0.1 に落ちた L2 で速度制御が 0.30 まで開け、実速度 2.2 m/s で壁へ。上限を v_max から出す
                                     # (見積もりの式で v_max の 1.3 倍、hw_params の rpm_model_fwd_gain 9.0・offset 0.045)。
                                     # 下限 0.16 は 10/11 に実機で発進・1 周できた上限 (低速でも動き出せるように)
                                     'rpm_model_max_throttle': PythonExpression(
                                         ["str(max(0.16, min(0.38, round(1.3 * float('", v_max, "' or 3.0) / 9.0 + 0.045, 3))))"])}),

        # LiDAR (無制限部門)。/scan の供給元。
        include(hw, 'lidar.launch.py', {},
                condition=IfCondition(use_lidar)),

        # スタート位置 (地図座標)。L1 の中心 y = 1.21 m で東向き。図面どおり 2.50 / 4.30 / 6.10 (1.80 m 間隔)。
        # LiDAR だけの裏付け (2026-10-10、車輪の距離を使わない):
        #   P1: 床の写り込みを除いたスキャン照合 2.41 m (適合度 0.88)
        #   P2: 待機中の地図照合 4.06〜4.10 m (適合度 0.81)、正面の距離 5.57 m は地図で x = 4.30 (y 0.95)〜4.54 (y 1.21)
        # ★ 10/10 の午後〜夕に使った 3.65 / 5.45 / 7.25 (+1.15 m) は誤り。「角が見えた時刻から車輪の距離ぶん戻る」
        #    逆算で出した値で、その車輪の距離が短く出ていた (同じ走行で v_max 0.6 に対し実際は約 1.4 m/s)。
        #    毎回 1.1〜1.3 m 東にずれた初期位置を与え、地図照合がそれを戻す、を繰り返していた。P3 は未確認
        include(loc, 'localization.launch.py', {
            'start_x': PythonExpression(["'", LaunchConfiguration('start_x'), "' or ",
                                         "{'1': '2.50', '2': '4.30', '3': '6.10'}.get('",
                                         start_lane, "', '2.50')"]),
            'start_y': LaunchConfiguration('start_y'),
            'start_yaw': LaunchConfiguration('start_yaw')}),
        # 予選ではカメラはデバッグ録画だけで走行に使わない (設計記録 C5・ユーザー方針 2026-09-28)。
        # 検出器は動かすが出力は /camera_debug/ へ逃がす
        include(perc, 'perception.launch.py', {'vehicle': LaunchConfiguration('vehicle'),
                                              'debug_view': debug_view,
                                               'use_camera': LaunchConfiguration('use_camera'),
                                               'use_parking': use_parking,
                                               'camera_for_driving': PythonExpression(
                                                   ["'false' if '", mode, "' == 'qualify' else 'true'"])}),

        # 測距 (LiDAR/ToF/超音波) + カメラ + IMU を融合して、姿勢・自己位置と
        # ローカル占有格子を作る。スキャンマッチングは LiDAR がある時だけ。
        include(fus, 'fusion.launch.py',
                {'use_scan_matching': PythonExpression(["'", use_lidar, "' if '", LaunchConfiguration('scan_match'), "' == 'true' else 'false'"]),
                 'stall_flag': LaunchConfiguration('rpm_model'),   # 見積もりは止められたことが分からないので LiDAR で見る。後輪センサなら要らない
                 'use_accel_speed': LaunchConfiguration('use_accel_speed'),
                 'use_magnetometer': LaunchConfiguration('use_mag'),
                 'map_wall_tol_m': LaunchConfiguration('map_wall_tol_m'),
                 'match_front_far_m': LaunchConfiguration('match_front_far_m'),
                 'match_along_min_gain': LaunchConfiguration('match_along_min_gain'),
                 'match_along_search_m': LaunchConfiguration('match_along_search_m'),
                 'front_along_gain': LaunchConfiguration('front_along_gain'),
                 'wheel_scale_learn_gain': LaunchConfiguration('wheel_scale_learn_gain'),
                 'obs_match_gain': LaunchConfiguration('obs_match_gain'),
                 'scan_latency_s': LaunchConfiguration('scan_latency_s'),
                 # 点をずらさないと、止まった車の場所がずれて線を選び間違えた (計算)
                 'grid_motion_comp': PythonExpression(["'true' if 'true' in ('", LaunchConfiguration('grid_motion_comp'), "', '", LaunchConfiguration('final_cars'), "') else 'false'"]),
                 'match_rate_hz': PythonExpression(["'8.0' if '", LaunchConfiguration('line_sight'), "' == 'true' else '5.0'"]),
                 'oncoming_detect': LaunchConfiguration('final_cars'),
                 'pose_confirm': LaunchConfiguration('line_sight'),
                 'pose_speed_err': LaunchConfiguration('pose_speed_err'),
                 'pose_min_gain': LaunchConfiguration('pose_min_gain'),
                 'pose_view_bad_ratio': LaunchConfiguration('pose_view_bad_ratio'),
                 'pose_view_tol_m': LaunchConfiguration('pose_view_tol_m'),
                 'health_age_grace_s': '0.17',
                 'use_keepout_areas': LaunchConfiguration('use_keepout_areas'),
                 'reloc_enable': LaunchConfiguration('reloc_enable'),
                 'zero_wheel_stop_s': '1.0',
                 'stall_check': 'false',             # ★ 2026-10-10 無効化: 待機中に立った「止められている」が直線で解除されず、車輪速 0 のまま急加速した
                 # ✎ 2026-11-07 夜 (なぜ 5 回): 0.3 s の移動平均は RPM センサ (1 パルス 3 cm) 用。10/10 にセンサを外して車輪速は
                 #   スロットルからの見積もり (なめらか) になったのに窓が残り、融合の速度が 0.10〜0.20 s 遅れていた (sim 段 3 で
                 #   強制ブレーキ・角の手前の減速の遅れ)。後輪センサ (1 本 3 cm) は 0.3 s の平均が要る
                 'wheel_speed_window_s': PythonExpression(["'0.0' if '", LaunchConfiguration('rpm_model'), "' == 'true' else '0.3'"]),
                 'profile': LaunchConfiguration('profile')},
                condition=IfCondition(use_fusion)),

        # 大域走路の参照 + その格子の上で経路を引くローカルプランナ。
        include(plan, 'planning.launch.py', {'profile': LaunchConfiguration('profile'),
                                            'vehicle': LaunchConfiguration('vehicle'),
                                            'route_name': route_name,
                                             'line_sight': LaunchConfiguration('line_sight'),
                                             'final_cars': LaunchConfiguration('final_cars'),
                                             'v_max': v_max},
                condition=IfCondition(use_fusion)),

        include(ctrl, 'control.launch.py', {'use_parking': use_parking,
                                            'use_planner': use_fusion,
                                            'v_max': v_max,
                                            'line_sight': LaunchConfiguration('line_sight'),
                                            'final_cars': LaunchConfiguration('final_cars'),
                                            'steer_tau_s': LaunchConfiguration('steer_tau_s'),
                                            'ff_gain': LaunchConfiguration('ff_gain'),
                                            'ff_offset': LaunchConfiguration('ff_offset'),
                                            'speed_kp': LaunchConfiguration('speed_kp'),
                                            'speed_kp_brake': LaunchConfiguration('speed_kp_brake'),
                                            'speed_ki': LaunchConfiguration('speed_ki'),
                                            'profile': LaunchConfiguration('profile'),
                                            'vehicle': LaunchConfiguration('vehicle')}),
        include(beh, 'behavior.launch.py', {'vehicle': LaunchConfiguration('vehicle'),
                                            'mode': mode,
                                            'start_lane': start_lane,
                                            'use_planner': use_fusion,
                                            'use_mppi': use_mppi}),

        # デバッグ録画。全トピックを対象にし、生画像 (/camera/image_raw、
        # 20 MB/s) と知覚のデバッグ画像だけ外す。カメラは JPEG 側
        # (/camera/image_raw/compressed) が入る。
        OpaqueFunction(function=_bag_record, condition=IfCondition(record)),
    ])


# bag に入れないトピック。生画像 (bgr8 640x360@30Hz) と知覚のデバッグ画像。
# それ以外 (/scan, /fusion/*, /route/status, /mppi/*, /drive_cmd, /vehicle_status,
# /behavior/*, /imu/*, /sensors/*, /camera/image_raw/compressed ...) は全部残す。
BAG_EXCLUDE = r'^(/camera/image_raw|/.*/debug_image|/parameter_events)$'


def _bag_record(context):
    mode = context.launch_configurations.get('mode', 'qualify')
    bag_dir = os.path.expanduser(context.launch_configurations.get('bag_dir', '~/bags'))
    os.makedirs(bag_dir, exist_ok=True)
    out = os.path.join(bag_dir, time.strftime('%Y%m%d_%H%M%S') + f'_{mode}')
    return [
        LogInfo(msg=['録画先: ', out]),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-a', '-x', BAG_EXCLUDE, '-o', out,
                 # 100 MB のキャッシュでまとめて書き、制御ノードと IO を取り合わない
                 '--max-cache-size', str(100 * 1024 * 1024)],
            name='rosbag_record', output='screen',
        ),
    ]
