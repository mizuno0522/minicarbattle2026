#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
シミュレータ側 (実車に無いもの) だけを起動する。

分割構成 (PC = シミュレータ / Jetson = 車両スタック、Ethernet 直結) の PC 側:

  [PC]     ros2 launch minicar_sim sim_host.launch.py
  [Jetson] ros2 launch minicar_sim vehicle_stack.launch.py
  [どちらか] ros2 topic pub -1 /run std_msgs/Bool "data: true"

ここに置くのは「実車では物理世界が肩代わりするもの」だけ:
  vehicle_sim … 物理 100 Hz・センサ合成 (LiDAR レイキャスト・合成カメラ)
  sim_viz     … RViz 用マーカー
  rviz2

Jetson の CPU で走るのは vehicle_stack.launch.py の方だけになるので、
Jetson 上の制御周期・solve 時間は実車に近い負荷で測れる。

★ use_lidar / use_camera / camera_lane / use_shortcut は
   vehicle_stack.launch.py 側と同じ値を渡すこと (センサの有無と
   経路の選択が両側で食い違うと、存在しないトピックを待ち続ける)。

1 台で全部動かすときは従来どおり sim.launch.py (本ファイルと
vehicle_stack.launch.py を両方 include している)。
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class VenueGfxArg(Substitution):
    """venue:= のとき、Linux では Vulkan で起動させる (-force-vulkan)。

    Linux のプレイヤーは何も指定しないと OpenGL Core で起動し、立体の会場 (GaussianSplatting の compute) が描けない (docs/unity_sim.md)。
    会場なしは従来どおり (OpenGL) にして、センサ画像と速さを変えない。
    """

    def __init__(self, venue):
        super().__init__()
        self._venue = venue

    def describe(self):
        return 'VenueGfxArg()'

    def perform(self, context):
        return '-force-vulkan' if context.perform_substitution(self._venue) and sys.platform.startswith('linux') else ''


def generate_launch_description():
    sim_pkg = get_package_share_directory('minicar_sim')
    sim_params = os.path.join(sim_pkg, 'config', 'sim.yaml')
    rviz_dir = os.path.join(sim_pkg, 'rviz')

    stuck_at = LaunchConfiguration('inject_stuck_at_s')
    wall_collision = LaunchConfiguration('wall_collision')
    sim_vehicle = PathJoinSubstitution([os.path.dirname(sim_params), ['vehicle_', LaunchConfiguration('vehicle'), '.yaml']])
    spawn_opponent = LaunchConfiguration('spawn_opponent')
    use_rviz = LaunchConfiguration('rviz')
    use_viz = LaunchConfiguration('viz')
    use_shortcut = LaunchConfiguration('use_shortcut')
    use_lidar = LaunchConfiguration('use_lidar')
    use_camera = LaunchConfiguration('use_camera')
    arrow_dir = LaunchConfiguration('arrow_dir')
    camera_lane = LaunchConfiguration('camera_lane')
    narrow_divider = LaunchConfiguration('narrow_divider')
    camera_backend = LaunchConfiguration('camera_backend')
    rviz_config = LaunchConfiguration('rviz_config')
    start_lateral = LaunchConfiguration('start_lateral_m')
    start_offset = LaunchConfiguration('start_offset_m')
    unity_player = LaunchConfiguration('unity_player')
    unity_ros_ip = LaunchConfiguration('unity_ros_ip')
    # Unity 描画は合成カメラを使うときだけ意味がある
    use_unity = PythonExpression(["'", use_camera, "' == 'true' and '",
                                  camera_backend, "' == 'unity'"])

    return LaunchDescription([
        DeclareLaunchArgument('race_physics', default_value='false',
                              description='true=2 台レース用の vehicle_sim_race.py (相手 /sim/rival_state との衝突・検出)'),
        DeclareLaunchArgument('vehicle', default_value='m05',
                              description='車両 m05|tt02 (config/vehicle_<vehicle>.yaml を重ねる)'),
        DeclareLaunchArgument('wall_collision', default_value='true',
                              description='壁を剛体として扱う (false=従来: 壁は運動に作用しない)'),
        DeclareLaunchArgument('inject_stuck_at_s', default_value='-1.0',
                              description='指定秒でスタックを注入して脱出動作を検証'),
        DeclareLaunchArgument('spawn_opponent', default_value='false',
                              description='前を走る仮想他車を配置して追い越しを検証'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz2 を起動して可視化する'),
        DeclareLaunchArgument('rviz_config', default_value='sim.rviz',
                              description='RViz2 の設定 (minicar_sim/rviz 内のファイル名か絶対パス)。'
                                          'sim.rviz=開発用 / sim_view.rviz=左カメラ・右コース全景の表示用'),
        DeclareLaunchArgument('viz', default_value='false',
                              description='RViz2 は起動せず sim_viz だけ動かす '
                                          '(別に立てた RViz へマーカーを送る)'),
        DeclareLaunchArgument('use_lidar', default_value='true',
                              description='RPLIDAR A1M8 相当の LiDAR で測距する (歪みを直す scan_deskew.py は vehicle_stack が起動する)'),
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='true=合成カメラ配信＋本物のarrow_detector等をsim内で検証'),
        DeclareLaunchArgument('camera_backend', default_value='opencv',
                              description='use_camera:=true の画像の描き手: '
                                          'opencv=vehicle_sim の射影描画 (既定) / '
                                          'unity=Unity プレイヤー (unity/MinicarSim) が描く。'
                                          '~/ros2_unity_ws を source しておくこと'),
        DeclareLaunchArgument('unity_player',
                              default_value=os.path.expanduser(
                                  '~/minicarbattle2026/unity/MinicarSim/Build/MinicarSim.x86_64'),
                              description='Unity プレイヤーの実行ファイル (unity/build_player.sh で作る)。'
                                          'none で起動しない (エディタの Play や手動起動で繋ぐとき)'),
        DeclareLaunchArgument('venue', default_value='',
                              description='写真と図面から作った立体の会場 (.ply) の絶対パス。空なら従来の見た目'),
        DeclareLaunchArgument('venue_chase', default_value='0',
                              description='1 で追従視点にも立体の会場を描く (重い)'),
        DeclareLaunchArgument('car', default_value='', description='自車の車体: b787 | nd | rx7 | ae86 (空なら従来の車体)'),
        DeclareLaunchArgument('rival_car', default_value='', description='相手の車体'),
        DeclareLaunchArgument('rival2_car', default_value='', description='3 台目の車体'),
        DeclareLaunchArgument('sound', default_value='auto', description='787B のエンジン音: auto (787B を選んだときだけ) | off'),
        DeclareLaunchArgument('unity_ros_ip', default_value='127.0.0.1',
                              description='Unity ⇔ ROS の中継が待ち受けるアドレス。'
                                          '同じ PC の Unity だけを受けるので既定は 127.0.0.1。'
                                          'ROS と Unity が別のホストに分かれるとき '
                                          '(Mac の Docker で ROS を回し、Unity は Mac ネイティブ) '
                                          'だけ 0.0.0.0 にする → docker/README.md'),
        DeclareLaunchArgument('start_lateral_m', default_value='0.0',
                              description='スタート位置の横ずらし [m, 左正] (複数台を横並びにするとき)'),
        DeclareLaunchArgument('truth_topics', default_value='false',
                              description='true=真値の /odom・/imu/yaw・/lane_info 等を車両スタックへ出す (従来の挙動)。'
                                          'false=実機と同じく車載センサから推定させる (真値は /sim/odom_truth)'),
        DeclareLaunchArgument('start_offset_m', default_value='0.0',
                              description='スタート位置を中心線に沿って前へずらす [m] (負で後ろ。複数台を縦に並べるとき)'),
        DeclareLaunchArgument('camera_lane', default_value='off',
                              description='合成カメラ時の lane_detector の扱い: '
                                          'compare=/lane_info_cam に出して真値と比較 / '
                                          'drive=/lane_info を明け渡して画像処理で走る / '
                                          'off=起動しない (既定。走行は測距主体で、'
                                          'カメラは⑥矢印・⑧駐車・他車検出に使う)'),
        DeclareLaunchArgument('narrow_divider', default_value='true',
                              description='false=⑤狭い道の中央仕切りを外す '
                                          '(予選ラウンドの条件。矢印は進行方向のみ)'),
        DeclareLaunchArgument('rear_diag_tof', default_value='false',
                              description='後ろの左右の斜めの ToF (±35°、ハード案の検証用。✎ 2026-10-01)'),
        DeclareLaunchArgument('range_sensors', default_value='none',
                              description='超音波・ToF を出すか: none (既定。いまの車には無い) / all / no_tof / no_sonar / rear_sonar_only / rear_only (後ろの超音波と斜め後ろの ToF だけ) '
                                          '(実機で不安定なときに外して走れるかの検証用。✎ 2026-10-06)'),
        DeclareLaunchArgument('range_flaky', default_value='',
                              description='不安定にするセンサの名前の頭 (カンマ区切り、例 sonar_rear)。range_drop_p・range_ghost_p と組で'),
        DeclareLaunchArgument('range_drop_p', default_value='0.0', description='1 回ごとに出さない確率'),
        DeclareLaunchArgument('range_ghost_p', default_value='0.0', description='1 回ごとに 0.03〜0.40 m の近い値を出す確率'),
        DeclareLaunchArgument('rear_diag_angle_deg', default_value='35.0',
                              description='後ろの斜めの ToF の向き (真後ろから外へ [度])。vehicle_stack の同名の引数と合わせる'),
        DeclareLaunchArgument('lidar_black_area', default_value='', description='トンネルの黒シートの模擬: この範囲 (x0,y0,x1,y1) の壁に当たった LiDAR の光線は返らない'),
        DeclareLaunchArgument('lidar_black_p', default_value='1.0', description='黒シートで返らない確率'),
        DeclareLaunchArgument('tof_black', default_value='false', description='true で ToF も黒シートで返らない'),
        DeclareLaunchArgument('wheel_speed_scale', default_value='1.0', description='車輪速の縮尺の誤り (較正のずれの模擬)'),
        DeclareLaunchArgument('lidar_mount_x_m', default_value='0.0', description='実際の LiDAR の取付 (sensor_fusion の値と違えると取付の測り違いを作れる)'),
        DeclareLaunchArgument('lidar_mount_y_m', default_value='0.0', description='同上'),
        DeclareLaunchArgument('lidar_mount_yaw_rad', default_value='0.0', description='同上 (向き)'),
        DeclareLaunchArgument('throttle_deadband_rev', default_value='0.0', description='ESC の後退の不感帯 (実機 10/7: 0.22)'),
        DeclareLaunchArgument('throttle_deadband_fwd', default_value='0.0', description='前進の不感帯'),
        DeclareLaunchArgument('wheel_pulse_coast', default_value='false', description='true で惰行中は車輪のパルスが出ない'),
        DeclareLaunchArgument('rpm_model', default_value='false',
                              description='true で RPM センサなし (実機 10/10 夕): 前進スロットルを 0.16 で頭打ち、車輪の距離はスロットルからの見積もり'),
        DeclareLaunchArgument('wheel_sensor', default_value='ideal',
                              description='車輪速のセンサ: ideal (連続値) / rear_ir (後輪の白い帯 6 本を数える。rpm_model:=false のとき)'),
        DeclareLaunchArgument('wheel_fault', default_value='', description='rear_ir の故障の模擬: dead@秒 / third@秒 / chatter'),
        DeclareLaunchArgument('throttle_map', default_value='linear',
                              description='linear (既定) / real (実機 10/10 の床の実測の式で速度が決まる)'),
        # rpm_model のスロットル上限と、throttle_map:=real の実際の速度の式 (real_*)・見積もりの式 (rpm_model_fwd_*)
        DeclareLaunchArgument('rpm_model_max_throttle', default_value='0.16'),
        DeclareLaunchArgument('real_fwd_gain', default_value='10.0'),
        DeclareLaunchArgument('real_fwd_offset', default_value='0.075'),
        DeclareLaunchArgument('real_v_max', default_value='1.2'),
        DeclareLaunchArgument('rpm_model_fwd_gain', default_value='10.0'),
        DeclareLaunchArgument('rpm_model_fwd_offset', default_value='0.075'),
        DeclareLaunchArgument('rpm_model_v_max', default_value='1.2'),
        DeclareLaunchArgument('rpm_model_kind', default_value='lag', description='見積もりの式: lag (2026-10-10〜の一次遅れ) / esc (2026-10-12 の録画から取り出した車の式)'),
        DeclareLaunchArgument('rpm_model_esc_gain', default_value='0.0'),
        DeclareLaunchArgument('lidar_height_m', default_value='0.100'),
        DeclareLaunchArgument('scan_topic', default_value='/scan_a1'),
        DeclareLaunchArgument('lidar_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('lidar_roll_deg', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch_per_decel_deg', default_value='0.0'),
        DeclareLaunchArgument('lidar_vib_deg', default_value='0.0'),
        DeclareLaunchArgument('lidar_latency_s', default_value='0.0', description='LiDAR の測ってから届くまでの遅れ [s] (実機は約 0.11)'),
        DeclareLaunchArgument('lidar_rolling', default_value='true', description='1 周のあいだの車の動きで歪むスキャン (RPLIDAR A1M8)'),
        DeclareLaunchArgument('lidar_rate_hz', default_value='7.2'),
        DeclareLaunchArgument('lidar_res_deg', default_value='0.333333'),
        DeclareLaunchArgument('lidar_noise_ratio', default_value='0.005', description='距離に比例するノイズの割合'),
        DeclareLaunchArgument('lidar_fov_deg', default_value='359.666667',
                              description='LiDAR の画角 [度]。自車の写り込みを避けて ±95 度に絞るのは scan_deskew.py'),
        DeclareLaunchArgument('arrow_follow', default_value='false',
                              description='複数台のレースで、中継で届く /sim/arrow_master の矢印に従う (race3.sh の相手役)'),
        DeclareLaunchArgument('arrow_sign_from_sim', default_value='false',
                              description='カメラの無い車に、看板に向かう間だけ sim の矢印を /arrow_sign で渡す (race3.sh の相手役)'),
        DeclareLaunchArgument('arrow_dir', default_value='random',
                              description='⑥矢印信号の向き: random(既定=決勝仕様) / alternate (周回ごとに必ず左右を入れ替える) / left / right / center'),
        DeclareLaunchArgument('use_shortcut', default_value='true',
                              description='true=②坂道ショートカット経由 (③ライトかく乱を通らない, 28.3m) / '
                                          'false=外周経路 (③を通る, 38.1m)'),

        # race_physics:=true で 2 台レース用の派生版 (vehicle_sim_race.py: 車どうしの衝突・相手を測距センサに写す・
        # LiDAR 検出からの /opponent_info は RIVAL_OPPONENT_INFO=1 のときだけ)。既定は元の vehicle_sim.py (1 台構成・ベンチの挙動は変えない)
        Node(package='minicar_sim',
             executable=PythonExpression(["'vehicle_sim_race.py' if '", LaunchConfiguration('race_physics'),
                                          "' == 'true' else 'vehicle_sim.py'"]),
             name='vehicle_sim', output='screen',
             parameters=[sim_params, sim_vehicle, {'inject_stuck_at_s': stuck_at,
                                      'wall_collision': wall_collision,
                                      'spawn_opponent': spawn_opponent,
                                      'use_shortcut': use_shortcut,
                                      'use_lidar': use_lidar,
                                      'use_camera': use_camera,
                                      'arrow_dir': arrow_dir,
                                      'arrow_follow': ParameterValue(LaunchConfiguration('arrow_follow'), value_type=bool),
                                      'rear_diag_tof': ParameterValue(LaunchConfiguration('rear_diag_tof'), value_type=bool),
                                      'range_sensors': LaunchConfiguration('range_sensors'),
                                      'lidar_black_area': LaunchConfiguration('lidar_black_area'),
                                      'lidar_black_p': ParameterValue(LaunchConfiguration('lidar_black_p'), value_type=float),
                                      'tof_black': ParameterValue(LaunchConfiguration('tof_black'), value_type=bool),
                                      'wheel_speed_scale': ParameterValue(LaunchConfiguration('wheel_speed_scale'), value_type=float),
                                      'lidar_mount_x_m': ParameterValue(LaunchConfiguration('lidar_mount_x_m'), value_type=float),
                                      'lidar_mount_y_m': ParameterValue(LaunchConfiguration('lidar_mount_y_m'), value_type=float),
                                      'lidar_mount_yaw_rad': ParameterValue(LaunchConfiguration('lidar_mount_yaw_rad'), value_type=float),
                                      'throttle_deadband_rev': ParameterValue(LaunchConfiguration('throttle_deadband_rev'), value_type=float),
                                      'throttle_deadband_fwd': ParameterValue(LaunchConfiguration('throttle_deadband_fwd'), value_type=float),
                                      'wheel_pulse_coast': ParameterValue(LaunchConfiguration('wheel_pulse_coast'), value_type=bool),
                                      'rpm_model': ParameterValue(LaunchConfiguration('rpm_model'), value_type=bool),
                                      'wheel_sensor': LaunchConfiguration('wheel_sensor'),
                                      'wheel_fault': ParameterValue(LaunchConfiguration('wheel_fault'), value_type=str),
                                      'throttle_map': LaunchConfiguration('throttle_map'),
                                      'lidar_latency_s': ParameterValue(LaunchConfiguration('lidar_latency_s'), value_type=float),
                                      'scan_topic': LaunchConfiguration('scan_topic'),
                                      'lidar_rolling': ParameterValue(LaunchConfiguration('lidar_rolling'), value_type=bool),
                                      'lidar_rate_hz': ParameterValue(LaunchConfiguration('lidar_rate_hz'), value_type=float),
                                      'lidar_res_deg': ParameterValue(LaunchConfiguration('lidar_res_deg'), value_type=float),
                                      'lidar_noise_ratio': ParameterValue(LaunchConfiguration('lidar_noise_ratio'), value_type=float),
                                      'lidar_height_m': ParameterValue(LaunchConfiguration('lidar_height_m'), value_type=float),
                                      'lidar_pitch_deg': ParameterValue(LaunchConfiguration('lidar_pitch_deg'), value_type=float),
                                      'lidar_roll_deg': ParameterValue(LaunchConfiguration('lidar_roll_deg'), value_type=float),
                                      'lidar_pitch_per_decel_deg': ParameterValue(LaunchConfiguration('lidar_pitch_per_decel_deg'), value_type=float),
                                      'lidar_vib_deg': ParameterValue(LaunchConfiguration('lidar_vib_deg'), value_type=float),
                                      'rpm_model_max_throttle': ParameterValue(LaunchConfiguration('rpm_model_max_throttle'), value_type=float),
                                      'real_fwd_gain': ParameterValue(LaunchConfiguration('real_fwd_gain'), value_type=float),
                                      'real_fwd_offset': ParameterValue(LaunchConfiguration('real_fwd_offset'), value_type=float),
                                      'real_v_max': ParameterValue(LaunchConfiguration('real_v_max'), value_type=float),
                                      'rpm_model_fwd_gain': ParameterValue(LaunchConfiguration('rpm_model_fwd_gain'), value_type=float),
                                      'rpm_model_fwd_offset': ParameterValue(LaunchConfiguration('rpm_model_fwd_offset'), value_type=float),
                                      'rpm_model_v_max': ParameterValue(LaunchConfiguration('rpm_model_v_max'), value_type=float),
                                      'rpm_model_kind': LaunchConfiguration('rpm_model_kind'),
                                      'rpm_model_esc_gain': ParameterValue(LaunchConfiguration('rpm_model_esc_gain'), value_type=float),
                                      'lidar_fov_deg': ParameterValue(LaunchConfiguration('lidar_fov_deg'), value_type=float),
                                      'range_flaky': LaunchConfiguration('range_flaky'),
                                      'rear_diag_angle_deg': ParameterValue(LaunchConfiguration('rear_diag_angle_deg'), value_type=float),
                                      'range_drop_p': ParameterValue(LaunchConfiguration('range_drop_p'), value_type=float),
                                      'range_ghost_p': ParameterValue(LaunchConfiguration('range_ghost_p'), value_type=float),
                                      'arrow_sign_from_sim': ParameterValue(LaunchConfiguration('arrow_sign_from_sim'), value_type=bool),
                                      'narrow_divider': narrow_divider,
                                      'camera_backend': camera_backend,
                                      'start_lateral_m': ParameterValue(start_lateral, value_type=float),
                                      'start_offset_m': ParameterValue(start_offset, value_type=float),
                                      'publish_truth_topics': ParameterValue(
                                          LaunchConfiguration('truth_topics'), value_type=bool),
                                      # camera_lane:=drive のときは真値 LaneInfo を止める
                                      'publish_lane': ParameterValue(
                                          PythonExpression(
                                              ["'", camera_lane, "' != 'drive'"]),
                                          value_type=bool)}]),

        # RViz2 用の可視化マーカー (見る人がいないときは動かさない)。
        # マーカー生成だけで 1 コアの 37% を使っていて、ベンチマークでは
        # そのぶんシムが実時間から遅れる。viz:=true にすれば RViz を
        # 別に立ち上げている場合でも出せる。
        Node(package='minicar_sim', executable='sim_viz.py',
             name='sim_viz', output='screen',
             parameters=[sim_params, sim_vehicle, {'use_shortcut': use_shortcut,
                                      'narrow_divider': narrow_divider}],
             condition=IfCondition(PythonExpression(
                 ["'", use_rviz, "' == 'true' or '", use_viz, "' == 'true'"]))),

        # Unity 描画: ROS ⇔ Unity の TCP 中継と、プレイヤー本体。
        # 中継は既定では同じ PC の Unity だけを受ける (127.0.0.1)。別のホストの
        # Unity から繋ぐときだけ unity_ros_ip:=0.0.0.0 にする。
        Node(package='ros_tcp_endpoint', executable='default_server_endpoint',
             name='ros_tcp_endpoint', output='screen',
             parameters=[{'ROS_IP': ParameterValue(unity_ros_ip, value_type=str),
                          'ROS_TCP_PORT': 10000}],
             condition=IfCondition(use_unity)),
        ExecuteProcess(
            cmd=[unity_player, '-rosip', '127.0.0.1', '-rosport', '10000',
                 '-gsply', LaunchConfiguration('venue'), '-gschase', LaunchConfiguration('venue_chase'),
                 VenueGfxArg(LaunchConfiguration('venue')),
                 '-owncar', LaunchConfiguration('car'), '-rivalcar', LaunchConfiguration('rival_car'),
                 '-rival2car', LaunchConfiguration('rival2_car'), '-sound', LaunchConfiguration('sound'),
                 '-logFile', os.path.expanduser('~/.ros/log/minicar_unity_player.log')],
            name='unity_player', output='screen',
            condition=IfCondition(PythonExpression(
                ["(", use_unity, ") and '", unity_player, "' not in ('', 'none')"]))),

        # RViz2 本体 (rviz:=false で無効化)
        Node(package='rviz2', executable='rviz2', name='rviz2',
             output='screen',
             arguments=['-d', PythonExpression(
                 ["__import__('os').path.join('", rviz_dir, "', '", rviz_config, "')"])],
             condition=IfCondition(use_rviz)),
    ])
