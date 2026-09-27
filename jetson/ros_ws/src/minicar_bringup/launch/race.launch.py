#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
本番走行の起動ファイル。これ 1 つで全ノードが立ち上がる。

予選ラウンド (3周タイムアタック):
    ros2 launch minicar_bringup race.launch.py mode:=qualify

決勝ラウンド (3分レース + 駐車チャレンジ):
    ros2 launch minicar_bringup race.launch.py mode:=final start_lane:=2

LiDAR を積まない / 故障した場合 (ToF x4 + 超音波 x2 + カメラだけで走る):
    ros2 launch minicar_bringup race.launch.py use_lidar:=false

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
    lidar_ip = LaunchConfiguration('lidar_ip')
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
        DeclareLaunchArgument('debug_view', default_value='false',
                              description='知覚のデバッグ画像を publish する'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_parking', default_value='true',
                              description='駐車チャレンジ関連ノードを起動する'),
        DeclareLaunchArgument('use_lidar', default_value='true',
                              description='北陽 UST-20LX を使う (無制限部門)。'
                                          'false なら ToF/超音波/カメラだけで走る'),
        DeclareLaunchArgument('lidar_ip', default_value='192.168.0.10',
                              description='UST-20LX の IP アドレス'),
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
        DeclareLaunchArgument('record', default_value='true',
                              description='rosbag でデバッグ録画する (台帳 C5)'),
        DeclareLaunchArgument('bag_dir', default_value='~/bags',
                              description='bag の保存先ディレクトリ'),

        LogInfo(msg=['起動モード: ', mode, ' / スタートレーン: ', start_lane,
                     ' / LiDAR: ', use_lidar, ' / フュージョン: ', use_fusion,
                     ' / MPPI: ', use_mppi, '(空=yaml) / v_max: ', v_max,
                     '(空=yaml) / 録画: ', record]),

        include(hw, 'hw.launch.py', {'serial_port': serial_port}),

        # LiDAR (無制限部門)。/scan の供給元。
        include(hw, 'lidar.launch.py', {'lidar_ip': lidar_ip},
                condition=IfCondition(use_lidar)),

        include(loc, 'localization.launch.py'),
        # 予選ではカメラはデバッグ録画だけで走行に使わない (設計記録 C5・ユーザー方針 2026-09-28)。
        # 検出器は動かすが出力は /camera_debug/ へ逃がす
        include(perc, 'perception.launch.py', {'vehicle': LaunchConfiguration('vehicle'),
                                              'debug_view': debug_view,
                                               'use_parking': use_parking,
                                               'camera_for_driving': PythonExpression(
                                                   ["'false' if '", mode, "' == 'qualify' else 'true'"])}),

        # 測距 (LiDAR/ToF/超音波) + カメラ + IMU を融合して、姿勢・自己位置と
        # ローカル占有格子を作る。スキャンマッチングは LiDAR がある時だけ。
        include(fus, 'fusion.launch.py',
                {'use_scan_matching': use_lidar,
                 'profile': LaunchConfiguration('profile')},
                condition=IfCondition(use_fusion)),

        # 大域走路の参照 + その格子の上で経路を引くローカルプランナ。
        include(plan, 'planning.launch.py', {'profile': LaunchConfiguration('profile'),
                                            'vehicle': LaunchConfiguration('vehicle'),
                                            'route_name': route_name,
                                             'v_max': v_max},
                condition=IfCondition(use_fusion)),

        include(ctrl, 'control.launch.py', {'use_parking': use_parking,
                                            'use_planner': use_fusion,
                                            'v_max': v_max,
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
