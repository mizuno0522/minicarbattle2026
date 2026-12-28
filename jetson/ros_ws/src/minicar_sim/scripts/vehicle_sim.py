#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
車両シミュレータ。実車なしで BT・コントローラ・アービタを検証するためのもの。

模擬する範囲:
  - 自転車モデルによる車両運動 (Tamiya M-05 相当。前輪駆動)
  - VL53L0X x4 / HC-SR04 x2 のレイキャスト
  - RPM センサ由来の車輪距離 (低μ区間ではスリップを注入)
  - IMU (ヨーレート / ピッチ / 振動 / 横加速度)
  - カメラ由来の LaneInfo と ArrowSign と /camera/brightness

  - 合成カメラ画像 (use_camera:=true)。床・ウォール・矢印LEDボード・他車を
    描いて /camera/image_raw に流し、本物の arrow_detector / lane_detector を
    sim 内で回せるようにする。既定 (use_camera:=false) では画像を作らず、
    LaneInfo / ArrowSign をコース真値から直接生成する。

模擬しないもの:
  - 実機カメラの魚眼歪み・露出制御。合成側は広角ピンホールなので、
    BEV は専用の bev_sim.yaml (scripts/make_bev_sim.py が生成) を使う。
    実写に対する画像処理の検証は録画データで行うこと (docs/testing.md 参照)。

起動時は minicar_hw / minicar_localization / minicar_perception を止めて、
本ノードがそれらのトピックを肩代わりする。
"""

import collections
import math
import time
import os

# BLAS/OpenMP のスレッド並列は、ここで扱うような小さな行列には割に合わない。
# スピン待ちで CPU を食い潰し、100Hz の物理ステップを遅らせるだけなので、
# numpy を import する前に 1 スレッドへ落とす。
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS',
           'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_v, '1')

import numpy as np

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from minicar_common.rear_wheel_tracker import RearWheelTracker, WheelStopGuard
from minicar_common.wheel_speed_model import ThrottleSpeedModel
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                       QoSDurabilityPolicy)

from std_msgs.msg import Float32, Float64, Bool, Float64MultiArray, Int32
from sensor_msgs.msg import Range, LaserScan, Image, MagneticField, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Point, TransformStamped
from tf2_ros import TransformBroadcaster

from minicar_msgs.msg import (DriveCommand, VehicleStatus, LaneInfo,
                              ArrowSign, OpponentInfo)

from course import (default_course, raycast, raycast_multi,
                    GIMMICK_AREAS, PARKING_SLOTS, surface_at, ARROW_SIGN)


# 矢印信号の向き。CENTER(直進=緑) は ArrowSign に DIR_CENTER が
# 入るまで arrow_detector と同じ内部コード 3 を使う。
_ARROW_DIR_CODES = {'left': ArrowSign.DIR_LEFT,
                    'right': ArrowSign.DIR_RIGHT,
                    'center': 3}
_ARROW_DIR_NAMES = {v: k.upper() for k, v in _ARROW_DIR_CODES.items()}



# race_manager がレース開始時に 1 回だけ送る制御トピック用。
# 購読側も TRANSIENT_LOCAL にしないと、起動が間に合わなかったときに
# 取りこぼす (実測: lap_counter が 0.296 秒遅れて enable を失った)。
LATCHED = QoSProfile(depth=1,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     history=QoSHistoryPolicy.KEEP_LAST)

class VehicleSim(Node):

    def __init__(self):
        super().__init__('vehicle_sim')

        self.declare_parameter('rate_hz', 100.0)
        # 実時間積分。true なら 1 ステップの dt を実測時間から取る。
        # 固定 dt だと、CPU が混んだときにシム時間だけが遅れ、
        # 「センサ更新 1 回あたりに車が進む距離」が実機より短くなる。
        # そのぶん制御が有利になり、ノードを足すたびに走りが変わってしまう。
        self.declare_parameter('realtime', True)
        self.declare_parameter('max_step_dt_s', 0.03)
        self.declare_parameter('wheelbase_m', 0.210)      # M-05
        self.declare_parameter('max_steer_rad', 0.42)
        self.declare_parameter('max_speed_mps', 3.0)
        self.declare_parameter('accel_time_constant', 0.35)
        self.declare_parameter('sensor_noise_m', 0.004)
        # 後方センサ: 超音波 x1 (真後ろ) + 45 度 ToF x2 (左後ろ/右後ろ)
        self.declare_parameter('rear_sonar_max_m', 2.0)
        # 後ろの左右の斜めの ToF (✎ 2026-10-01、ハード案の検証用。既定は無し)。後端の角から ±rear_diag_angle で外向き
        self.declare_parameter('rear_diag_tof', False)
        # 超音波・ToF を出すか (all / none / no_tof / no_sonar)。実機で不安定なときに外して走れるかの検証用 (✎ 2026-10-06)
        self.declare_parameter('range_sensors', 'none')
        # 不安定なセンサの模擬 (✎ 2026-10-07): range_flaky の名前で始まるセンサは、1 回ごとに range_drop_p で出さない
        # (途切れ)、range_ghost_p で 0.03〜0.40 m の近い値 (誤検出・他車の超音波の混信) を出す
        # トンネルの漆黒シートの模擬 (✎ 2026-10-07、設計記録の未評価リスク①): lidar_black_area (x0,y0,x1,y1) の中の壁に
        # 当たった LiDAR の光線は lidar_black_p の確率で返らない (他車は返る)。tof_black なら ToF (LiDAR から切り出す) も
        # 同じく返らない。前の超音波は影響を受けない。wheel_speed_scale は車輪速の縮尺の誤り (較正のずれ)
        self.declare_parameter('lidar_black_area', '')
        self.declare_parameter('lidar_black_p', 1.0)
        self.declare_parameter('tof_black', False)
        self.declare_parameter('wheel_speed_scale', 1.0)
        # 実機の ESC・RPM センサの癖 (✎ 2026-10-08、10/7 の実走 fwd_lidar.py より):
        #   throttle_deadband_rev/fwd: スロットルがこれ未満では動かない (後退は 0.12 で動かず 0.22 で動き出した)。
        #     超えたぶんを 0〜1 に伸ばし直して目標速度にする
        #   wheel_pulse_coast: True で惰行中 (|スロットル| < 0.05) は車輪のパルスが出ない (疑いあり、1 例)
        self.declare_parameter('throttle_deadband_rev', 0.0)
        self.declare_parameter('throttle_deadband_fwd', 0.0)
        self.declare_parameter('wheel_pulse_coast', False)
        # 実機 10/10 夕の構成 (RPM センサなし、✎ 2026-10-10): rpm_model が True なら arduino_bridge.py と同じく
        #   前進のスロットルを rpm_model_max_throttle で頭打ちにし、車輪の距離は実際の回転ではなくスロットルからの見積もり
        #   (前進 v=10*(thr-0.075)、後退 v=1.5*(|thr|-0.08)、一次遅れ 0.3 s) を出す。壁で止まっても見積もりは進む
        #   throttle_map: linear (既定、スロットル x max_speed_mps) / real (実機 10/10 の床の実測と同じ式で目標速度を決める)
        self.declare_parameter('rpm_model', False)
        # 車輪速のセンサ (rpm_model が False のとき)。ideal = 従来の連続値、rear_ir = 後輪の白い帯 6 本を数える赤外線センサ。
        #   rear_ir は駆動しない右の後輪の回転を 1 本 (約 30 mm) ずつ数え、arduino_bridge.py と同じ RearWheelTracker に通す。
        #   スロットルの上限は rpm_model_max_throttle を使う。帯の間隔には ±15% のむらを付ける
        self.declare_parameter('wheel_sensor', 'ideal')
        self.declare_parameter('rear_wheel_y_m', -0.07)            # 模擬する車輪の本当の横位置 (左が正)
        self.declare_parameter('wheel_lateral_offset_m', -0.07)    # 計算側が思っている横位置 (hw_params と同じ)
        # 故障の模擬: '' / dead@秒 (数えなくなる) / third@秒 (3 本に 1 本) / chatter (止まっている間、毎秒 60 本数える)
        self.declare_parameter('wheel_fault', '')
        self.declare_parameter('rpm_model_max_throttle', 0.16)
        self.declare_parameter('throttle_map', 'linear')
        # throttle_map: real のときの車の実際の速度 v = gain * (thr - offset)、上限 real_v_max。
        # 見積もり (rpm_model_fwd_*、arduino_bridge.py の同名のパラメータ) と違えると「見積もりが外れた車」になる
        self.declare_parameter('real_fwd_gain', 10.0)
        self.declare_parameter('real_fwd_offset', 0.075)
        self.declare_parameter('real_v_max', 1.2)
        # ✎ 2026-11-04: スロットル → 一定速度を表で (比例 real_fwd_* の代わり)。実機は低いスロットルで比例より遅く、
        # 上で比例より速い (10/29 の録画)。[0.0] (既定) なら比例のまま。表の外は端の値、上限は real_v_max
        self.declare_parameter('real_fwd_curve_thr', [0.0])
        self.declare_parameter('real_fwd_curve_v', [0.0])
        self.declare_parameter('rpm_model_fwd_gain', 10.0)
        self.declare_parameter('rpm_model_fwd_offset', 0.075)
        self.declare_parameter('rpm_model_v_max', 1.2)
        # 見積もりの立ち上がりと減速の率 (arduino_bridge.py と同じ式)。coast_decel が負なら従来どおり一次遅れだけ
        self.declare_parameter('rpm_model_tau_s', 0.3)
        self.declare_parameter('rpm_model_coast_decel', -1.0)
        self.declare_parameter('rpm_model_brake_gain', 0.0)
        self.declare_parameter('rpm_model_brake_max', 4.5)
        self.declare_parameter('rpm_model_reverse_wait_s', 0.0)
        # 見積もりの式 (arduino_bridge.py の同名のパラメータ、実装は minicar_common/wheel_speed_model.py を共有): lag / esc
        self.declare_parameter('rpm_model_esc_gain', 0.0)   # ✎ 2026-11-07: esc の見積もりの傾き (0 = ESC_DEFAULTS)
        self.declare_parameter('rpm_model_kind', 'lag')
        # --- 実機の録画から取り出した車の特性 (2026-10-13、tools/realcar_run/ident_truth.py) ---
        # throttle_map: esc のときの前後の運動。速度は LiDAR を地図に当て直して出した値 (車輪速センサなし)。
        #   前進: 加速度 = min(esc_accel_max, (real_fwd_gain * (thr - real_fwd_offset) - v) / esc_tau_s)。
        #         駆動が足りないときは惰行の減速まで (ESC は前進スロットルではブレーキを掛けない)
        #   惰行・ブレーキ: 減速度 = esc_coast_c0 + esc_coast_c1 * v + esc_brake_gain * |thr|
        #   止まった所から esc_breakaway_throttle 未満では動き出さない。前進のあとの後退は負のスロットルが esc_reverse_delay_s 続いてから (FW v3.6)
        self.declare_parameter('esc_tau_s', 0.83)
        self.declare_parameter('esc_accel_max', 2.8)
        self.declare_parameter('esc_coast_c0', 0.6)
        self.declare_parameter('esc_coast_c1', 0.2)
        self.declare_parameter('esc_brake_gain', 1.5)
        self.declare_parameter('esc_breakaway_throttle', 0.0)
        self.declare_parameter('esc_reverse_delay_s', 1.2)
        #   大きく切ったときの抵抗 (ドライブシャフトの折れ角・タイヤの引きずり): 減速度 = esc_steer_drag_gain * max(0, |曲率| - esc_steer_drag_kappa0)
        self.declare_parameter('esc_steer_drag_gain', 0.0)
        self.declare_parameter('esc_steer_drag_kappa0', 0.7)
        # 舵: 指令 (steer_norm) → 実際の曲率 [1/m] の表。空なら従来どおり 指令 x max_steer_rad の舵角。
        #   steer_limit_norm はブリッジの上限 (hw_params)、steer_delay_s はむだ時間、steer_tau_s は一次遅れ
        self.declare_parameter('steer_curve_cmd', [0.0])
        self.declare_parameter('steer_curve_kappa', [0.0])
        self.declare_parameter('steer_limit_norm', 1.0)
        self.declare_parameter('steer_delay_s', 0.0)
        self.declare_parameter('steer_tau_s', 0.0)
        # steer_backlash_norm: 舵の遊び (指令の単位、幅)。向きを変えるときは遊びの幅を詰めるまで舵が動かない (既定 0 = 無効)
        self.declare_parameter('steer_backlash_norm', 0.0)
        self.declare_parameter('range_flaky', '')
        self.declare_parameter('range_drop_p', 0.0)
        self.declare_parameter('range_ghost_p', 0.0)
        self.declare_parameter('rear_diag_angle_deg', 35.0)
        self.declare_parameter('rear_diag_max_m', 1.2)
        self.declare_parameter('publish_ground_truth', True)
        # 配信レートは物理の刻みと分けて持つ。rclpy はコールバック 1 回に
        # 約 1ms かかるので、100Hz の /odom を 9 ノードが購読すると
        # 受信側だけで 1 コアの 77% を使ってしまう (実測)。制御は 20〜50Hz
        # なので、物理は 100Hz のまま配信だけ落とす。
        self.declare_parameter('odom_rate_hz', 50.0)     # /odom, TF, IMU
        self.declare_parameter('slow_rate_hz', 20.0)     # /distance, /sim/*

        # --- 路面ごとの摩擦係数 (4輪それぞれの位置で引く) ---
        # ここが走りを決める。④は外が人工芝(高μ)・内が滑り板(低μ)で、
        # 境界を跨ぐと左右で μ が変わりヨーモーメントが立つ。
        self.declare_parameter('mu_carpet', 0.85)      # パンチカーペット
        self.declare_parameter('mu_turf', 1.05)        # ④人工芝 (高μ)
        self.declare_parameter('mu_slip_plate', 0.25)  # ④滑り板 (低μ)
        self.declare_parameter('mu_rough', 0.55)       # ⑦でこぼこ (接地が断続)
        self.declare_parameter('mu_slope', 0.70)       # ②坂道の黒いスポンジシート
        # 駆動方式。M-05 は前輪駆動 (FF) で、前輪が加速と旋回を兼ねる。
        self.declare_parameter('drivetrain', 'front')      # front/rear/all
        self.declare_parameter('drive_load_share', 0.60)   # 静止時の駆動輪荷重割合
        # ★ 車両重量。摩擦限界 (a=μg) には質量が出てこないので、これが
        #   効くのは motor_force_n との組でモーター律速を作るところ。
        #   素の M-05 は 1.1〜1.3kg だが、Jetson / モバイルバッテリー /
        #   DC-DC / LiDAR / センサ / マウントプレートで 1kg 以上増える。
        self.declare_parameter('vehicle_mass_kg', 2.5)
        # ★ 駆動輪が路面に出せる力 [N]。実測して合わせること。
        #   既定 6.0N の根拠: 素のシャーシ (1.2kg) なら 5.0m/s² =
        #   カーペットの摩擦限界ちょうどに届く、という仮定。
        #   艤装後 2.5kg では 2.4m/s² となりモーター律速になる。
        #   実測方法: 直線で 0→2.0m/s の到達時間 t を測り F = m・(2.0/t)。
        self.declare_parameter('motor_force_n', 6.0)
        # ★ 重心高 [m]。前後の荷重移動 (ΔW/W = a_x・h/(g・L)) に効く。
        #   FF は加速すると駆動輪の荷重が抜けるので、高いほど加速が鈍る。
        #   Jetson とプレートが上に載るぶん素のシャーシより高い。
        self.declare_parameter('cog_height_m', 0.06)
        self.declare_parameter('vehicle_length_m', 0.40)   # ヨー慣性の計算に使う
        self.declare_parameter('slide_damp_ratio', 0.35)   # 横滑りを止める力 / μg
        self.declare_parameter('slide_share', 0.35)        # 横力不足のうち横滑りに回る割合
        self.declare_parameter('rough_drag_per_s', 0.9)    # ⑦の速度比例抵抗
        self.declare_parameter('rough_yaw_noise', 0.12)    # ⑦のヨー外乱 (rad/s)
        self.declare_parameter('slope_grade', 0.08)        # ②の勾配 (dz/dx)
        self.declare_parameter('vehicle_half_width_m', 0.11)
        # 車輪スリップ率。ゴムタイヤは限界でも 10〜15% 程度しか滑らず、
        # 限界を超えたところで急に空転する。elastic が限界時のスリップ率、
        # runaway が限界超過ぶんの空転係数。
        # (cmd_arbiter のトラクションコントロールが tc_slip_target=0.12 を
        #  見ているので、ここが過大だと TC が常時介入してしまう)
        self.declare_parameter('slip_elastic', 0.12)
        self.declare_parameter('slip_runaway', 0.60)
        # 制動中の車輪スリップの向き。false (従来) は加速と同じく車輪が速く回る扱い、
        # true は物理どおり車輪が遅くなる (ロック側)。sim 2026-09-26: 従来の扱いだと
        # 強い制動で路面推定が低μと誤判定し、ヘアピンで 0.6 m/s まで落ちていた。
        self.declare_parameter('brake_slip_underspeed', True)   # 制動中は車輪が遅くなる (実機と同じ向き)
        # --- 壁の剛体衝突 (2026-09-27) ---
        # 従来は壁が車体の運動に一切作用せず、v_max≥4 m/s の走りは壁を
        # 突き抜けて周回していた (G0 報告 §6g)。車体を 3 枚のディスク
        # (後軸から wall_disc_offsets_m、半径 wall_disc_radius_m。bench_eval の
        # body_clear と同じ形) で表し、壁に達したら押し戻して法線速度を消し、
        # 接線速度はクーロン摩擦 (μ=wall_friction × 法線衝撃) で減らす。
        # 接触点が重心から外れていれば回転も受ける (wall_yaw_couple)。
        self.declare_parameter('wall_collision', True)
        self.declare_parameter('wall_friction', 0.5)
        self.declare_parameter('wall_restitution', 0.0)
        self.declare_parameter('wall_disc_radius_m', 0.095)
        self.declare_parameter('wall_disc_offsets_m', [-0.05, 0.13, 0.30])
        self.declare_parameter('wall_yaw_couple', 1.0)
        self.declare_parameter('wall_yaw_tau_s', 0.15)   # 接触で受けた回転の減衰時定数
        self.declare_parameter('accel_noise', 0.25)       # /imu/data_raw の加速度雑音 [m/s^2]
        self.declare_parameter('inject_stuck_at_s', -1.0)  # 秒。負なら無効
        self.declare_parameter('stuck_duration_s', 3.0)
        # 縦方向の内訳ログ (発進しない件の追跡用)。既定 false。
        self.declare_parameter('debug_motion', False)

        # --- 仮想他車 (決勝の追い越し検証用) ---
        # spawn_opponent=True で、自車の少し前を低速で走る相手を1台配置する。
        self.declare_parameter('spawn_opponent', False)
        self.declare_parameter('opponent_speed_mps', 0.6)
        self.declare_parameter('opponent_lap_s', 0.0)      # >0: この時間で 1 周する速さの配分で走る (決勝並み = 8.57)。0 = 一定の速さ
        self.declare_parameter('opponent_lead_m', 0.8)     # 初期の車間
        self.declare_parameter('opponent_lateral_m', 0.0)  # コリドー中心からの横位置
        # 真値ベースで /opponent_info も publish するか
        # (opponent_detector を使わず BT/制御だけ検証したいとき true)
        self.declare_parameter('publish_opponent_info', True)
        # 走行ルート: true=②坂道ショートカット経由(③ライトかく乱を通らない)
        self.declare_parameter('use_shortcut', True)
        # ⑤狭い道の中央仕切り。試走会/予選/決勝すべてで設置 (△3 p.30-31)。false は比較検証用
        self.declare_parameter('narrow_divider', True)

        # --- LiDAR (RPLIDAR A1M8 相当) ---
        # 無制限クラス向け。use_lidar=True で /scan を配信し、そのスキャンから
        # 角度セクタ最小で仮想 ToF を切り出して既存の ToF トピックに流す
        # (制御側 wall_follow はそのまま流用できる)。
        self.declare_parameter('use_lidar', True)
        self.declare_parameter('lidar_fov_deg', 359.666667)
        self.declare_parameter('lidar_res_deg', 0.333333)  # 角度分解能 (1080 点/周)
        self.declare_parameter('lidar_rate_hz', 7.2)       # 実測 7.2 Hz (0.14 s/周)
        self.declare_parameter('lidar_max_range_m', 12.0)
        self.declare_parameter('lidar_min_range_m', 0.15)
        # 取付位置 (base_link 基準)。実機は車体前方に載せるので、
        # sim もそこから射出しないと融合側の格子と食い違う。
        # ★ minicar_fusion/config/fusion.yaml の lidar_mount_* と必ず同じ値にすること。
        # 測ってから届くまでの遅れ [s] (実機 2026-10-11: 壁の端の見え方から約 0.11 s)。スキャンをこの時間だけ持ってから出す
        self.declare_parameter('lidar_latency_s', 0.0)
        # ✎ 2026-12-27 RPLIDAR A1M8: 1 周 (1/lidar_rate_hz 秒) をかけて ROS の角度 +180 → −180 度の順に測り、スタンプは 1 周の始まり
        self.declare_parameter('lidar_rolling', True)
        self.declare_parameter('lidar_noise_ratio', 0.005)
        self.declare_parameter('lidar_mount_x_m', 0.0)
        self.declare_parameter('lidar_mount_y_m', 0.0)
        self.declare_parameter('lidar_mount_yaw_rad', 0.0)
        self.declare_parameter('lidar_sector_deg', 30.0)   # 仮想ToF切り出し窓(全幅)

        # --- 合成カメラ (非魚眼・ピンホール) ---
        # use_camera=True で /camera/image_raw を配信し、本物の
        # arrow_detector / lane_detector 等をsim内で検証できるようにする。
        # まずは床＋矢印LEDボード＋他車を描画する (壁/レーンは順次追加)。
        self.declare_parameter('use_camera', False)
        # 画像の描き手。opencv = このノードで射影描画 (既定) /
        # unity = Unity (unity/MinicarSim) が /sim/render_state の姿勢で描いて
        # /camera/image_raw を出す。このノードは描かず、輝度だけ受け取った画像から取る。
        self.declare_parameter('camera_backend', 'opencv')
        # スタート位置をコース中心線から横へずらす [m, 左正]。
        # 複数台を同じスタートラインに横並びで置くとき用 (unity/race2.sh)。
        self.declare_parameter('start_lateral_m', 0.0)
        # スタート位置を中心線に沿って前へずらす [m] (負で後ろ)。複数台を縦に並べるとき用。
        # 周回判定 (lap_counter) は自分のスタートからの累積ヨーと距離で数えるので、
        # ずらしても周回タイムは公平なまま。
        self.declare_parameter('start_offset_m', 0.0)
        # 実機に無い「真値」を車両スタックの入力トピックに出すか。false (既定) では、
        # 真値の位置・走行距離は /sim/odom_truth・/sim/distance_truth (採点と表示専用) に出し、
        # /odom・/distance・TF・/imu/yaw 等は出さない。車両スタック側で実機と同じ
        # imu_filter_node (/imu/data_raw・/imu/mag から) と odometry_node (車輪距離＋IMU の
        # 推測航法) が作る。sim だけ正確な自己位置が取れる状態をやめる (2026-09-28)
        self.declare_parameter('publish_truth_topics', False)
        self.declare_parameter('cam_width', 320)
        self.declare_parameter('cam_height', 240)
        self.declare_parameter('cam_fov_deg', 120.0)   # 既定は sim.yaml と同値
        self.declare_parameter('cam_mount_height_m', 0.12)
        self.declare_parameter('cam_pitch_deg', 12.0)      # 下向き
        # 実機 camera_node の crop_top_frac と一致させること
        self.declare_parameter('cam_crop_top_frac', 0.10)
        self.declare_parameter('cam_rate_hz', 20.0)
        # 真値 LaneInfo の配信。本物の lane_detector に明け渡すときは false。
        self.declare_parameter('publish_lane', True)
        # ウォール (SPF 1x4 = 19x89mm を立てた白板 + 下部の赤ストライプ) と
        # カーペットの描画。lane_detector は「床色の適応学習 + 赤/白ウォール
        # 検出」でコリドーを切り出すので、この 2 つが無いと sim で検証できない。
        self.declare_parameter('cam_draw_walls', True)
        self.declare_parameter('wall_height_m', 0.089)     # 板の高さ (SPF 1x4 の 89 mm)
        # 規約 p.34: 板は床から 30 mm 浮かせてあり、上端は約 120 mm。
        # 「制限部門マシンのタイヤ中心までの高さが 30mm。壁に衝突したときに滑り込まない隙間」
        self.declare_parameter('wall_base_m', 0.030)
        # 測距センサのビーム高さ。板の帯 (wall_base 〜 wall_base+wall_height) の外だと
        # 壁の下 (上) を抜けて見えない。実機の取付高さを入れて確認するための値。
        self.declare_parameter('tof_height_m', 0.060)
        self.declare_parameter('sonar_height_m', 0.060)
        self.declare_parameter('lidar_height_m', 0.100)
        # ✎ 2026-11-04: 走査面の傾き (実機は輪ゴム留めの台で前下がり約 0.9 度・ブレーキや揺れで動く)。
        # 光線ごとに壁に当たる距離でのビームの高さを見て、帯の下ならすき間を抜けて床、上なら越えて返らない、
        # 壁より手前で床に届けば床の距離を返す。どれも 0 (既定) なら従来どおり。
        #   pitch_deg: 前下がりが + / roll_deg: 右下がりが + / pitch_per_decel_deg: 減速 1 m/s2 あたりの前下がりの増え
        #   vib_deg: 走行中 (0.2 m/s 以上) のスキャンごとの揺れ (標準偏差) / floor_return_p: 床に当たった光線が返る確率
        self.declare_parameter('lidar_pitch_deg', 0.0)
        self.declare_parameter('lidar_roll_deg', 0.0)
        self.declare_parameter('lidar_pitch_per_decel_deg', 0.0)
        self.declare_parameter('lidar_vib_deg', 0.0)
        self.declare_parameter('lidar_floor_return_p', 0.7)
        self.declare_parameter('wall_tile_m', 0.45)        # 板 1 枚の長さ
        # 実物は白ボードの下側に赤ストライプが入る (2025 車載画像で確認)
        self.declare_parameter('wall_stripe_ratio', 0.38)
        self.declare_parameter('cam_render_range_m', 6.0)  # これより遠い壁は描かない
        # カーペットの斑点。BEV 位相相関の対地速度推定に模様が要る。
        self.declare_parameter('cam_floor_speckle', True)
        self.declare_parameter('floor_speckle_pitch_m', 0.06)

        # --- IMU / 地磁気 ---
        # ジャイロのバイアスとノイズ。積分ヨーは必ずドリフトするので、
        # pose_fusion (地磁気でバイアス推定) の効果を検証できる。
        self.declare_parameter('gyro_bias_dps', 0.7)
        self.declare_parameter('gyro_noise_dps', 0.4)
        self.declare_parameter('gyro_residual_bias_dps', 0.05)   # 起動時較正の残り (実機 9/19: ほぼ 0)
        # 地磁気 (AK8963 相当)。会場は鉄骨/SUS支柱で乱れるため、
        # 一様磁場 + ハードアイアン + 局所擾乱ゾーンで模擬する。
        self.declare_parameter('mag_field_ut', 46.0)       # 水平成分の強さ [uT]
        self.declare_parameter('mag_declination_deg', 0.0)  # 磁北とodom X軸のずれ
        self.declare_parameter('mag_noise_ut', 0.6)
        self.declare_parameter('mag_hard_iron_ut', [1.5, -2.0])
        # 擾乱ゾーン: (x, y, 半径, 付加磁場uT)。既定はトンネル(鉄骨)の八角コーナー
        self.declare_parameter('mag_disturb_zone', [9.6, 2.0, 1.2, 28.0])
        self.declare_parameter('publish_mag', True)

        # 矢印信号の向き。'random' は決勝どおり左右がランダムに決まる。
        # 'left'/'right'/'center' を指定すると固定でき、検証で両側を試せる。
        self.declare_parameter('arrow_dir', 'random')
        # random のとき、周回ごとに引き直すか (本番は毎周指示が変わる想定)
        self.declare_parameter('arrow_random_each_lap', True)
        # 複数台のレース (race3.sh) で信号を 1 つにそろえる (✎ 2026-09-28)。どの sim も今の向きを
        # /sim/arrow_dir に出し、arrow_follow の sim は中継で届いた /sim/arrow_master に従う (自分では変えない)
        self.declare_parameter('arrow_follow', False)
        # カメラの無い車 (race3.sh の相手役) に、看板に向かっている間だけ sim の矢印を /arrow_sign で渡す
        # (カメラで見えている状態のまね)。自車 (青) はカメラの arrow_detector で読むので使わない
        self.declare_parameter('arrow_sign_from_sim', False)

        p = self.get_parameter
        self.dt = 1.0 / float(p('rate_hz').value)
        self.realtime = bool(p('realtime').value)
        self.max_step_dt = float(p('max_step_dt_s').value)
        self._last_step_t = None
        self._lag_warned = 0.0
        self.L = float(p('wheelbase_m').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.max_speed = float(p('max_speed_mps').value)
        self.tau = float(p('accel_time_constant').value)
        self.noise = float(p('sensor_noise_m').value)
        self.rear_sonar_max = float(p('rear_sonar_max_m').value)
        self.rear_diag = bool(p('rear_diag_tof').value)
        rs = str(p('range_sensors').value)
        self._range_off = (('sonar', 'tof') if rs == 'none' else ('tof',) if rs == 'no_tof'
                           else ('sonar',) if rs == 'no_sonar'
                           else ('sonar_front', 'tof') if rs == 'rear_sonar_only'
                           else ('sonar_front', 'tof_left', 'tof_right', 'tof_fl', 'tof_fr') if rs == 'rear_only'
                           else ('sonar_front',) if rs == 'no_front_sonar'
                           else ())
        ba = [float(v) for v in str(p('lidar_black_area').value).split(',') if v.strip()]
        self.black_area = tuple(ba) if len(ba) == 4 else None
        self.black_p = float(p('lidar_black_p').value)
        self.tof_black = bool(p('tof_black').value)
        self.wheel_scale = float(p('wheel_speed_scale').value)
        self.db_rev = float(p('throttle_deadband_rev').value)
        self.db_fwd = float(p('throttle_deadband_fwd').value)
        self.pulse_coast = bool(p('wheel_pulse_coast').value)
        self.rpm_model = bool(p('rpm_model').value)
        self.rpm_model_max_thr = float(p('rpm_model_max_throttle').value)
        self.rear_ir = str(p('wheel_sensor').value) == 'rear_ir' and not self.rpm_model
        self.wheel_y = float(p('wheel_lateral_offset_m').value)
        self.wheel_y_true = float(p('rear_wheel_y_m').value)
        _wf = str(p('wheel_fault').value).split('@')
        self.wheel_fault, self.wheel_fault_t = _wf[0], float(_wf[1]) if len(_wf) > 1 else 0.0
        if self.rear_ir:
            circ = math.pi * 0.0572
            gaps = np.array([1.10, 0.88, 1.05, 0.93, 1.15, 0.89]); gaps *= circ / gaps.sum()
            self.rng_chatter = np.random.default_rng(7)
            self._band_edges, self._band_circ = np.cumsum(gaps), circ
            self._band_s, self._band_n, self._band_third = 0.013, 0, 0
            self._rear = RearWheelTracker(circ / 6, lateral_offset_m=self.wheel_y)
            self._rear_dt, self._rear_v, self._rear_thr = 0.0, 0.0, 0.0
            self._guard, self._guard_out = WheelStopGuard(), None
        self.throttle_map = str(p('throttle_map').value)
        self.real_map = tuple(float(p(k).value) for k in ('real_fwd_gain', 'real_fwd_offset', 'real_v_max'))
        _ct = [float(v) for v in p('real_fwd_curve_thr').value]; _cv = [float(v) for v in p('real_fwd_curve_v').value]
        self.real_curve = (np.array(_ct), np.array(_cv)) if len(_ct) >= 2 and len(_ct) == len(_cv) else None
        self.model_map = tuple(float(p(k).value) for k in
                               ('rpm_model_fwd_gain', 'rpm_model_fwd_offset', 'rpm_model_v_max'))
        self._model_v = 0.0
        self.model_tau = max(1e-3, float(p('rpm_model_tau_s').value))
        self.model_coast = float(p('rpm_model_coast_decel').value)
        self.model_brake_gain = float(p('rpm_model_brake_gain').value)
        self.model_brake_max = float(p('rpm_model_brake_max').value)
        self.esc = {k: float(p('esc_' + k).value) for k in
                    ('tau_s', 'accel_max', 'coast_c0', 'coast_c1', 'brake_gain', 'breakaway_throttle', 'reverse_delay_s',
                     'steer_drag_gain', 'steer_drag_kappa0')}
        self._neg_thr_t = 0.0
        self._esc_last_fwd = False
        self.model_rev_wait = float(p('rpm_model_reverse_wait_s').value)
        self._model = ThrottleSpeedModel(
            kind=str(p('rpm_model_kind').value), gain=self.model_map[0], offset=self.model_map[1], v_max=self.model_map[2],
            tau_s=self.model_tau, coast_decel=self.model_coast, brake_gain=self.model_brake_gain,
            brake_max=self.model_brake_max, reverse_wait_s=self.model_rev_wait,
            esc=({'gain': float(p('rpm_model_esc_gain').value)} if float(p('rpm_model_esc_gain').value) > 0.0 else None))
        sc = [float(v) for v in p('steer_curve_cmd').value]
        sk = [float(v) for v in p('steer_curve_kappa').value]
        self.steer_curve = (np.array(sc), np.array(sk)) if len(sc) >= 3 and len(sc) == len(sk) else None
        self.steer_limit = float(p('steer_limit_norm').value)
        self.steer_delay = float(os.environ.get('MINICAR_SIM_STEER_DELAY', p('steer_delay_s').value))  # 検証用の上書き
        self.steer_tau = float(os.environ.get('MINICAR_SIM_STEER_TAU', p('steer_tau_s').value))
        self.steer_backlash = float(os.environ.get('MINICAR_SIM_STEER_BACKLASH', p('steer_backlash_norm').value))  # 検証用の上書き
        self._steer_play = 0.0
        self._steer_q = collections.deque()
        self.lidar_latency = float(p('lidar_latency_s').value)
        self.lidar_rolling = bool(p('lidar_rolling').value)
        self.lidar_noise_ratio = float(p('lidar_noise_ratio').value)
        self._pose_hist = collections.deque(maxlen=400)     # (時刻, x, y, yaw)
        self._scan_q = collections.deque()
        self._flaky = tuple(x for x in str(p('range_flaky').value).split(',') if x)
        self._drop_p = float(p('range_drop_p').value)
        self._ghost_p = float(p('range_ghost_p').value)
        self.rear_diag_ang = math.radians(float(p('rear_diag_angle_deg').value))
        self.rear_diag_max = float(p('rear_diag_max_m').value)
        self.odom_period = 1.0 / max(1e-3, float(p('odom_rate_hz').value))
        self.slow_period = 1.0 / max(1e-3, float(p('slow_rate_hz').value))
        self._t_odom_pub = 0.0
        self._t_slow_pub = 0.0
        self.mu_table = {
            None: float(p('mu_carpet').value),
            'TUNNEL': float(p('mu_carpet').value),
            'LIGHT': float(p('mu_carpet').value),
            'MU_HIGH': float(p('mu_turf').value),
            'MU_LOW': float(p('mu_slip_plate').value),
            'ROUGH': float(p('mu_rough').value),
            'SLOPE': float(p('mu_slope').value),
        }
        self.drive = str(p('drivetrain').value).strip().lower()
        self.drive_load = float(p('drive_load_share').value)
        self.mass = float(p('vehicle_mass_kg').value)
        self.motor_force = float(p('motor_force_n').value)
        self.cog_h = float(p('cog_height_m').value)
        self.veh_len = float(p('vehicle_length_m').value)
        self._a_x_prev = 0.0
        self._ds_wheel_pending = 0.0     # 前回の配信からの車輪の走行距離 [m]
        self.slide_damp = float(p('slide_damp_ratio').value)
        self.slide_share = float(p('slide_share').value)
        self.rough_drag = float(p('rough_drag_per_s').value)
        self.rough_yaw_noise = float(p('rough_yaw_noise').value)
        self.slope_grade = float(p('slope_grade').value)
        self.half_w = float(p('vehicle_half_width_m').value)
        # 左右μ差のヨーモーメント係数 = (トレッド/2) / (Iz/m)。
        # Iz/m ≒ (長さ² + 幅²)/12 なので、車体寸法から出す
        # (TT-02 で 4.9、M-05 は小さいぶん大きくなる)。
        self.yaw_split_k = self.half_w / max(
            1e-6, (self.veh_len ** 2 + (2 * self.half_w) ** 2) / 12.0)
        self.slip_elastic = float(p('slip_elastic').value)
        self.slip_runaway = float(p('slip_runaway').value)
        self.brake_slip_under = bool(p('brake_slip_underspeed').value)
        self.wall_collision = bool(p('wall_collision').value)
        self.wall_mu = float(p('wall_friction').value)
        self.wall_e = float(p('wall_restitution').value)
        self.wall_r = float(p('wall_disc_radius_m').value)
        self.wall_offsets = [float(v) for v in p('wall_disc_offsets_m').value]
        self.wall_couple = float(p('wall_yaw_couple').value)
        self.wall_w_tau = max(1e-3, float(p('wall_yaw_tau_s').value))
        self.accel_noise = float(p('accel_noise').value)
        self._wall_w = 0.0         # 壁接触で受けた回転 (ヨーレートに足す、減衰)
        self._wall_contact = False
        self._wall_hits = 0        # 接触の回数 (接触が始まった回数)
        self._wall_hit_vn_max = 0.0
        self._a_long = 0.0         # 縦加速度 (IMU 用)
        self._imu_dv = [0.0, 0.0]  # 衝突で失った速度の累積 (車体座標、IMU 配信ごとに清算)
        self._t_imu_pub = None
        self.vy = 0.0            # 車体横方向の滑り速度 (左が正)
        self._slip_ratio = 0.0
        self._rough_w = 0.0      # ⑦のヨー外乱 (有色雑音)
        self._yaw_split = 0.0    # 左右μ差による持続的なヨー
        self._pitch = 0.0
        self._a_lat = 0.0
        self._rough_frac = 0.0
        self.stuck_at = float(p('inject_stuck_at_s').value)
        self.stuck_dur = float(p('stuck_duration_s').value)
        # 位置指定のスタック注入 (検証用): MINICAR_STUCK_AT_XY="x,y,t_min"。
        # sim 時刻 t_min 以降に (x,y) の 0.20 m 以内へ初めて入った時に注入する
        # (⑤狭い道の中など、時刻では狙えない場所用)。
        self._stuck_xy = None
        _sxy = os.environ.get('MINICAR_STUCK_AT_XY', '')
        if _sxy:
            self._stuck_xy = tuple(float(v) for v in _sxy.split(','))
        # 位置指定のスピン注入 (検証用): MINICAR_SPIN_AT_XY="x,y,t_min,角度rad,秒"。
        # 他車に押されて回された場面を 1 台で作る (逆向きにされた後の復帰の試験)。
        # ヨーレートに足すので、ジャイロ (/imu/yaw_rate) にもそのまま出る
        self._spin_xy = None
        self._spin_w = 0.0
        self._spin_until = -1.0
        # 位置の飛び (検証用): MINICAR_POS_KICK_AT_XY="x,y,t_min,dx,dy" [m、地図の向き]。車輪・IMU には出さない
        # = 他の車に押されて自己位置がずれた状態を作る (✎ 2026-09-30、N4 の検証)
        self._pos_kick = None
        _pk = os.environ.get('MINICAR_POS_KICK_AT_XY', '')
        if _pk:
            self._pos_kick = tuple(float(v) for v in _pk.split(','))
        # 向きの飛び (検証用): MINICAR_YAW_KICK_AT_XY="x,y,t_min,角度deg"
        self._yaw_kick = None
        _yk = os.environ.get('MINICAR_YAW_KICK_AT_XY', '')
        if _yk:
            self._yaw_kick = tuple(float(v) for v in _yk.split(','))
        _spn = os.environ.get('MINICAR_SPIN_AT_XY', '')
        if _spn:
            self._spin_xy = tuple(float(v) for v in _spn.split(','))
        self.debug_motion = bool(p('debug_motion').value)
        self._dbg_t = 0.0
        self._dbg_wall0 = None
        self._dbg_simt0 = 0.0
        self._dbg_steps = 0

        self.spawn_opp = bool(p('spawn_opponent').value)
        self.opp_speed = float(p('opponent_speed_mps').value)
        self.opp_lap = float(p('opponent_lap_s').value)
        self.opp_profile = None
        self.opp_lead = float(p('opponent_lead_m').value)
        self.opp_lat = float(p('opponent_lateral_m').value)
        self.pub_opp_info = bool(p('publish_opponent_info').value)
        self.opp_s = None      # 他車のコース弧長 (spawn 後に初期化)

        self.use_lidar = bool(p('use_lidar').value)
        self.lidar_fov = math.radians(float(p('lidar_fov_deg').value))
        self.lidar_res = math.radians(float(p('lidar_res_deg').value))
        self.lidar_rate = float(p('lidar_rate_hz').value)
        self.lidar_max = float(p('lidar_max_range_m').value)
        self.lidar_min = float(p('lidar_min_range_m').value)
        self.lidar_mx = float(p('lidar_mount_x_m').value)
        self.lidar_my = float(p('lidar_mount_y_m').value)
        # 実際の取付の向き (✎ 2026-10-07)。sensor_fusion の lidar_mount_yaw_rad (既定 0) と違えると取付の測り違いを作れる
        self.lidar_myaw = float(p('lidar_mount_yaw_rad').value)
        self.lidar_sector = math.radians(float(p('lidar_sector_deg').value))
        # 車体前方を中心とした 270° のビーム角 (車体座標)
        n_beams = int(round(self.lidar_fov / self.lidar_res)) + 1
        self.lidar_angles = np.linspace(-self.lidar_fov / 2.0,
                                        self.lidar_fov / 2.0, n_beams)

        self.use_camera = bool(p('use_camera').value)
        self.camera_backend = str(p('camera_backend').value).strip().lower()
        if self.camera_backend not in ('opencv', 'unity'):
            self.get_logger().warn(
                f"camera_backend='{self.camera_backend}' は不明。opencv として扱う")
            self.camera_backend = 'opencv'
        self.unity_camera = self.use_camera and self.camera_backend == 'unity'
        # Unity に姿勢を渡すのはカメラを使わない場合も (複数台レースの表示用)
        self.unity_render = self.camera_backend == 'unity'
        self.cam_w = int(p('cam_width').value)
        self.cam_h = int(p('cam_height').value)
        self.cam_pitch = math.radians(float(p('cam_pitch_deg').value))
        self.cam_hm = float(p('cam_mount_height_m').value)
        self.cam_rate = float(p('cam_rate_hz').value)
        # 合成カメラはピンホール描画なので画角 180 度以上は表現できない
        # (tan が発散・反転する)。実機の IMX219-222 は 222 度だが、sim では
        # その中心側だけを見ている扱いにして 170 度で頭打ちにする。
        fov_deg = float(p('cam_fov_deg').value)
        if fov_deg >= 170.0:
            self.get_logger().warn(
                f"cam_fov_deg={fov_deg:.0f} はピンホール描画では表現できない。"
                f"170 度に丸めた (魚眼の中心側だけを写す扱い)")
            fov_deg = 170.0
        fov = math.radians(max(10.0, fov_deg))
        self.cam_f = (self.cam_w / 2.0) / math.tan(fov / 2.0)
        self.cam_cx = self.cam_w / 2.0
        self.cam_cy = self.cam_h / 2.0
        # 実機 camera_node の crop_top_frac と同じ量を配信直前に捨てる。
        # 描画は cam_h のまま行い、切るのは publish_camera の最後だけ
        # (地平線や標識の描画式はクロップ前の cam_cy を前提にしている)。
        self._cam_crop_top_px = int(round(
            self.cam_h * min(0.6, max(0.0, float(p('cam_crop_top_frac').value)))))
        self.gyro_bias = math.radians(float(p('gyro_bias_dps').value))
        self.gyro_noise = math.radians(float(p('gyro_noise_dps').value))
        self.gyro_residual_bias = math.radians(float(p('gyro_residual_bias_dps').value))
        self.mag_field = float(p('mag_field_ut').value)
        self.mag_decl = math.radians(float(p('mag_declination_deg').value))
        self.mag_noise = float(p('mag_noise_ut').value)
        self.mag_hard_iron = [float(v) for v in p('mag_hard_iron_ut').value]
        self.mag_zone = [float(v) for v in p('mag_disturb_zone').value]
        self.pub_mag_on = bool(p('publish_mag').value)

        self.publish_lane = bool(p('publish_lane').value)
        if not bool(p('publish_truth_topics').value):
            self.publish_lane = False       # 真値の LaneInfo は実機に無い (実機はカメラの lane_detector)
        self.draw_walls = bool(p('cam_draw_walls').value)
        self.wall_base = float(p('wall_base_m').value)
        self.wall_h = self.wall_base + float(p('wall_height_m').value)   # 上端の高さ
        self._sees_wall = {}
        for key in ('tof', 'sonar', 'lidar'):
            h = float(p(f'{key}_height_m').value)
            ok = self.wall_base <= h <= self.wall_h
            self._sees_wall[key] = ok
            if not ok:
                self.get_logger().error(
                    f'{key} のビーム高さ {h * 1000:.0f} mm は板の帯 '
                    f'{self.wall_base * 1000:.0f}〜{self.wall_h * 1000:.0f} mm の外。壁が見えない (最大距離を返す)')
        self.lidar_h = float(p('lidar_height_m').value)
        self.lidar_tilt = tuple(math.radians(float(p(k).value)) for k in
                                ('lidar_pitch_deg', 'lidar_roll_deg', 'lidar_pitch_per_decel_deg', 'lidar_vib_deg'))
        self.lidar_floor_p = float(p('lidar_floor_return_p').value)
        self.wall_tile = float(p('wall_tile_m').value)
        self.stripe_ratio = float(p('wall_stripe_ratio').value)
        self.render_range = float(p('cam_render_range_m').value)
        self.floor_speckle = bool(p('cam_floor_speckle').value)
        self.speckle_pitch = float(p('floor_speckle_pitch_m').value)

        self.course = default_course(
            use_shortcut=bool(self.get_parameter('use_shortcut').value),
            narrow_divider=bool(self.get_parameter('narrow_divider').value))
        self.segs = self.course.wall_segments()
        if self.use_camera:
            self._build_wall_tiles()

        # 矢印ゲートの世界座標 (⑥ 標識)。コースの ARROW_GATE 特徴位置を使う。
        self.arrow_gate_xyz = self._arrow_gate_position()

        # --- 車両状態 ---
        c, cum = self.course.center, self.course.cum_len
        s0 = float(self.get_parameter('start_offset_m').value) % self.course.total_length
        i = min(int(np.searchsorted(cum, s0, side='right')) - 1, len(c) - 2)
        f = (s0 - cum[i]) / max(1e-9, cum[i + 1] - cum[i])
        self.x = float(c[i][0] + f * (c[i + 1][0] - c[i][0]))
        self.y = float(c[i][1] + f * (c[i + 1][1] - c[i][1]))
        self.yaw = math.atan2(c[i + 1][1] - c[i][1], c[i + 1][0] - c[i][0])
        lat = float(self.get_parameter('start_lateral_m').value)
        self.x -= lat * math.sin(self.yaw)
        self.y += lat * math.cos(self.yaw)
        self.v = 0.0
        self.steer = 0.0
        self.distance = 0.0
        self.sim_time = 0.0

        self.cmd_throttle = 0.0
        self.cmd_steer = 0.0
        self.armed = False
        # 指令の失効 (実機の arduino_bridge と同じく、cmd_timeout_s 指令が来なければスロットルを 0 に)。
        # 以前は最後の指令を持ち続け、車両スタックが止まった後も 3 m/s で走り続けた (2026-09-28 の分割試験)
        self.declare_parameter('cmd_timeout_s', 0.3)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_s').value)
        self._cmd_t = None               # 最後に指令を受けた時刻 (monotonic、壁時計)
        self._cmd_stale = False

        self.rng = np.random.default_rng(0)

        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        # --- Publisher (実ノードの代替) ---
        self.pub_tof_l = self.create_publisher(Range, '/sensors/tof_left', sensor_qos)
        self.pub_tof_r = self.create_publisher(Range, '/sensors/tof_right', sensor_qos)
        # 前方45度の斜めToF (カーブ先読み用の追加2個 → 計4個構成)
        self.pub_tof_fl = self.create_publisher(Range, '/sensors/tof_fl', sensor_qos)
        if self.rear_diag:
            self.pub_tof_rl = self.create_publisher(Range, '/sensors/tof_rl', sensor_qos)
            self.pub_tof_rr = self.create_publisher(Range, '/sensors/tof_rr', sensor_qos)
        self.pub_tof_fr = self.create_publisher(Range, '/sensors/tof_fr', sensor_qos)
        self.pub_sonar = self.create_publisher(Range, '/sensors/sonar_front', sensor_qos)
        # 後方センサは超音波 1 本だけ。前方マウントの LiDAR は後ろ 90 度が
        # 死角なので、後退時に見えるのはこのセンサだけになる。
        self.pub_sonar_rear = self.create_publisher(
            Range, '/sensors/sonar_rear', sensor_qos)
        # ✎ 2026-11-04: 実機と同じく /scan_raw に出して床除去のフィルタを挟めるように (既定は従来どおり /scan)
        self.declare_parameter('scan_topic', '/scan_a1')
        self.pub_scan = self.create_publisher(LaserScan, str(self.get_parameter('scan_topic').value), sensor_qos)
        # Unity 描画時は Unity 側が /camera/image_raw の唯一の発行者になる
        if not self.unity_camera:
            self.pub_cam = self.create_publisher(Image, '/camera/image_raw', sensor_qos)
        # Unity に渡す描画状態 (姿勢と、画像に写る動的なもの)。並びは
        # RENDER_STATE_FIELDS。Unity は受け取った stamp を画像の stamp にするので、
        # 画像の鮮度は「その姿勢を配信した時刻」基準になる (描画遅延が年齢に乗る)。
        self.pub_render = (self.create_publisher(Float64MultiArray,
                                                 '/sim/render_state', 10)
                           if self.unity_render else None)
        self.pub_wheel = self.create_publisher(Float32, '/sensors/wheel_distance', 10)
        self.pub_status = self.create_publisher(VehicleStatus, '/vehicle_status', 10)

        self.truth_topics = bool(self.get_parameter('publish_truth_topics').value)
        # 真値は常に /sim/* に出す (採点・表示専用)。/odom・/distance は truth_topics のときだけ
        self.pub_odom_truth = self.create_publisher(Odometry, '/sim/odom_truth', 20)
        self.pub_dist_truth = self.create_publisher(Float64, '/sim/distance_truth', 10)
        self.pub_odom = (self.create_publisher(Odometry, '/odom', 20)
                         if self.truth_topics else None)
        self.pub_dist = (self.create_publisher(Float64, '/distance', 10)
                         if self.truth_topics else None)
        # シミュレーション時間 (壁時計ではなくこれで採点する。CPU が混むと
        # シム時間は実時間より遅れるので、壁時計だと負荷の重い構成が
        # 不当に遅く見える。実際にカメラ有りで 1.56 倍に伸びていた)
        self.pub_simtime = self.create_publisher(Float32, '/sim/time', 10)
        # 路面の摩擦モデルの真値 (HUD で見るための可視化用。実機には無い)
        self.pub_mu = self.create_publisher(Float32, '/sim/mu', 10)
        self.pub_sideslip = self.create_publisher(Float32, '/sim/sideslip', 10)
        self.pub_wslip = self.create_publisher(Float32, '/sim/wheel_slip', 10)
        self.pub_yaw = self.create_publisher(Float32, '/imu/yaw', 20)
        self.pub_yaw_rate = self.create_publisher(Float32, '/imu/yaw_rate', 20)
        self.pub_pitch = self.create_publisher(Float32, '/imu/pitch', 20)
        self.pub_vib = self.create_publisher(Float32, '/imu/vibration_rms', 10)
        self.pub_lat = self.create_publisher(Float32, '/imu/lateral_accel', 20)
        # 実機の mpu9250_node と同じ形の IMU (加速度は重力込み、車体座標)。
        # 壁衝突の衝撃がここに出るので、BTContext の衝突検知が sim でも試せる。
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 20)
        self.pub_wall = self.create_publisher(Bool, '/sim/wall_contact', 10)
        self.pub_wall_hits = self.create_publisher(Float32, '/sim/wall_hits', 10)
        self.pub_mag = self.create_publisher(MagneticField, '/imu/mag', 10)

        self.pub_lane = self.create_publisher(LaneInfo, '/lane_info', 10)
        self.pub_arrow = self.create_publisher(ArrowSign, '/arrow_sign', 10)
        self.pub_arrow_dir = self.create_publisher(Int32, '/sim/arrow_dir', 10)
        self.pub_bright = self.create_publisher(Float32, '/camera/brightness', 10)
        self.pub_gs = self.create_publisher(Float32, '/perception/ground_speed', 10)
        self.pub_opp = self.create_publisher(OpponentInfo, '/opponent_info', 10)
        self.pub_opp_pose = self.create_publisher(Float64MultiArray, '/sim/opponent_pose', 10)

        self.tf = TransformBroadcaster(self)

        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_cmd, 10)
        self.create_subscription(Bool, '/odom/reset', self.cb_reset, LATCHED)

        self.create_timer(self.dt, self.step)
        self.create_timer(0.05, self.publish_sensors)
        self.create_timer(0.05, self.publish_perception)
        if self.use_lidar:
            self.create_timer(1.0 / self.lidar_rate, self.publish_lidar)
        if self.unity_camera:
            # 描かない。/camera/brightness は Unity の画像の平均輝度から出す
            # (zone_estimator のトンネル判定を実際の見え方と整合させる)。
            self.create_subscription(Image, '/camera/image_raw',
                                     self.cb_unity_image, sensor_qos)
        elif self.use_camera:
            from cv_bridge import CvBridge
            import cv2 as _cv2
            self.cv2 = _cv2
            # OpenCV のスレッド並列は、他ノードと CPU を奪い合って
            # 物理ステップ (100Hz) を遅らせるだけなので切る。
            _cv2.setNumThreads(1)
            self.cam_bridge = CvBridge()
            # 毎フレームの正規乱数生成は重い (5ms) ので、あらかじめ数枚分を
            # int16 で作っておいて順に足す。見た目のランダムさは十分。
            if self.noise > 0:
                self._noise_bank = [
                    self.rng.normal(0, 3.0, (self.cam_h, self.cam_w, 1))
                    .repeat(3, axis=2).astype(np.int16)
                    for _ in range(8)]
                self._noise_i = 0
            self.create_timer(1.0 / self.cam_rate, self.publish_camera)

        # 矢印はスタートごとにランダムで左右が決まる (決勝仕様)。
        # arrow_dir:=left|right|center を渡せば固定でき、検証で両側を試せる。
        self.arrow_each_lap = bool(p('arrow_random_each_lap').value)
        want = str(p('arrow_dir').value).strip().lower()
        # alternate: 周回ごとに必ず左右を入れ替える (検証で両側を同じ回数ずつ試す。random は同じ向きが続く)
        self.arrow_alternate = (want == 'alternate')
        if self.arrow_alternate:
            want = 'random'
        if want in _ARROW_DIR_CODES:
            self.arrow_dir = _ARROW_DIR_CODES[want]
        else:
            if want not in ('', 'random'):
                self.get_logger().warn(
                    f"arrow_dir='{want}' は不明。random として扱う "
                    f"(有効値: {'/'.join(_ARROW_DIR_CODES)}/random)")
            self.arrow_dir = int(self.rng.integers(1, 3))
        self.arrow_random = self.arrow_dir not in _ARROW_DIR_CODES.values() or \
            want in ('', 'random')
        self.arrow_follow = bool(p('arrow_follow').value)
        self.arrow_from_sim = bool(p('arrow_sign_from_sim').value)
        if self.arrow_follow:
            self.arrow_random = False          # 向きは /sim/arrow_master に従う
            self.create_subscription(Int32, '/sim/arrow_master', self._cb_arrow_master, 10)
        self.create_timer(0.5, self._publish_arrow_dir)

        if self.unity_camera:
            self.get_logger().info(
                "カメラ画像は Unity が描画する (/sim/render_state → /camera/image_raw)")
        self.get_logger().info(
            f"VehicleSim started. コース全長 {self.course.total_length:.2f}m, "
            f"矢印={_ARROW_DIR_NAMES[self.arrow_dir]}, "
            f"測距={self._lidar_desc() if self.use_lidar else '固定ToF'}, "
            f"超音波・ToF={'なし' if set(self._range_off) >= {'sonar', 'tof'} else ('一部なし ' + '・'.join(self._range_off)) if self._range_off else 'あり'}"
            f"{', 合成カメラON' if self.use_camera else ''}"
        )

    def _lidar_desc(self):
        """起動ログ用: 実際の LiDAR の設定 (✎ 2026-12-28 前は固定の文字「UST-20LX相当」だった)。"""
        return (f"LiDAR({self.lidar_rate:g} Hz・画角 {math.degrees(self.lidar_fov):.0f} 度・{math.degrees(self.lidar_res):.2f} 度刻み・"
                f"{'1 周のあいだの動きでゆがむ' if self.lidar_rolling else 'ゆがみなし'}・"
                f"距離のノイズ {self.lidar_noise_ratio * 100:g} %・{self.get_parameter('scan_topic').value})")

    # -----------------------------------------------------------------
    def cb_cmd(self, msg: DriveCommand):
        self._cmd_t = time.monotonic()
        if self._cmd_stale:
            self._cmd_stale = False
            self.get_logger().info('指令が戻った')
        self.cmd_throttle = msg.throttle_norm
        self.cmd_steer = msg.steer_norm
        self.armed = not msg.disarm

    def _count_bands(self, ds, thr, dt):
        """後輪が ds [m] 転がる間に、センサの前を通った白い帯の本数を足す"""
        def count(s):
            turns = math.floor(s / self._band_circ)
            return turns * 6 + int(np.searchsorted(self._band_edges, s - turns * self._band_circ, side='right'))
        n0 = count(self._band_s)
        self._band_s += ds
        n = abs(count(self._band_s) - n0)
        if self.wheel_fault == 'dead' and self.sim_time >= self.wheel_fault_t:
            n = 0
        elif self.wheel_fault == 'third' and self.sim_time >= self.wheel_fault_t:
            self._band_third += n
            n = self._band_third // 3
            self._band_third -= 3 * n
        elif self.wheel_fault == 'chatter' and abs(self.v) < 0.02 and self.rng_chatter.random() < 60.0 * dt:
            n += 1
        self._band_n += n
        self._rear_dt += dt
        self._rear_thr = thr

    def cb_reset(self, msg: Bool):
        if msg.data:
            self.distance = 0.0
            self.sim_time = 0.0
            if self.rear_ir:
                self._rear.reset()
                self._guard.reset()
                self._guard_out = None
            # 配信スケジュールも一緒に戻す。これを忘れると sim_time だけが
            # 巻き戻り、publish_odom の間引き判定
            #   sim_time - _t_odom_pub < odom_period
            # が「巻き戻したぶんの秒数」ずっと成立し続けて **/odom が丸ごと
            # 止まる**。race_manager はレース開始時に /odom/reset を出すので、
            # 起動から開始までの待ち時間 (run_sim.sh は 9 秒) と同じ長さだけ
            # 下流が盲目になり、実際には走っている車を BT がスタックと誤認して
            # 脱出動作に入る。
            self._t_odom_pub = 0.0
            self._t_slow_pub = 0.0

    # =================================================================
    # 路面の摩擦と運動方程式
    # =================================================================
    G = 9.81

    def _wheel_mu(self, dt):
        """
        4輪それぞれが乗っている路面から μ を引く。

        タイヤ位置は base_link (後軸) を原点に、前軸 +L / 左右 ±半車幅。
        返すのは (前軸μ, 後軸μ, 左μ, 右μ, 全体μ, でこぼこ接地率)。
        左右のμが違うとき (低μ板を跨いだとき) に、あとでヨーモーメントを立てる。
        """
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hw = self.half_w
        mus = {}
        rough = 0
        for ax, lx in (('f', self.L), ('r', 0.0)):
            for sd, ly in (('l', hw), ('r', -hw)):
                wx = self.x + lx * c - ly * s
                wy = self.y + lx * s + ly * c
                surf = surface_at(wx, wy)
                mus[ax + sd] = self.mu_table.get(surf, self.mu_table[None])
                if surf == 'ROUGH':
                    rough += 1
        mu_f = 0.5 * (mus['fl'] + mus['fr'])
        mu_r = 0.5 * (mus['rl'] + mus['rr'])
        mu_l = 0.5 * (mus['fl'] + mus['rl'])
        mu_rt = 0.5 * (mus['fr'] + mus['rr'])
        return mu_f, mu_r, mu_l, mu_rt, 0.5 * (mu_f + mu_r), rough / 4.0

    def _slope_pitch(self):
        """
        ②坂道の勾配から車体ピッチを出す。

        坂は x 方向に三角形 (前半が登り・後半が下り) なので、進行方向が
        逆でも登り/下りが自動的に入れ替わる。pitch>0 が鼻上げ。
        """
        for name, x0, y0, x1, y1 in GIMMICK_AREAS:
            if name != 'SLOPE':
                continue
            if not (x0 <= self.x <= x1 and y0 <= self.y <= y1):
                return 0.0
            grade = self.slope_grade if self.x < (x0 + x1) / 2.0 \
                else -self.slope_grade
            return math.atan(grade * math.cos(self.yaw))
        return 0.0

    def _dbg_motion(self, target_v, v, a_cmd, a_x_pure, a_x_cap, util_y,
                    mu_drive, a_x):
        """縦方向の内訳を 5Hz で出す (debug_motion:=true のときだけ)。

        「指令は出ているのに車が動かない」を追うための一時的な観測点。
        スロットル → target_v → a_cmd → a_x → v のどこで落ちるかを見る。
        """
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._dbg_t < 0.2:
            return
        # シム時刻が実時間からどれだけ遅れたか。CPU が足りず step() が
        # 回らないと、車は「動いていない」のではなく「シム時間が進んで
        # いない」だけになる。両者は外から見分けがつかないので必ず出す。
        if self._dbg_wall0 is None:
            self._dbg_wall0 = now
            self._dbg_simt0 = self.sim_time
        lag = (now - self._dbg_wall0) - (self.sim_time - self._dbg_simt0)
        steps = self._dbg_steps
        self._dbg_steps = 0
        self._dbg_t = now
        self.get_logger().info(
            f"[MOTION] lag={lag:+.2f}s steps/s={steps / 0.2:.0f} "
            f"armed={int(self.armed)} thr={self.cmd_throttle:+.3f} "
            f"tgt_v={target_v:+.3f} v={v:+.4f} a_cmd={a_cmd:+.3f} "
            f"a_pure={a_x_pure:.3f} a_cap={a_x_cap:.3f} util_y={util_y:.3f} "
            f"mu_d={mu_drive:.3f} a_x={a_x:+.3f} pitch={self._pitch:+.4f} "
            f"x={self.x:.3f} y={self.y:.3f}")

    def _integrate_motion(self, dt, target_v, stuck):
        """
        タイヤの摩擦限界つき自転車モデルを 1 ステップ進める。

        運動学だけのモデルだと「舵を切れば必ず曲がる」ので、低μ板に乗っても
        でこぼこ道でも走りが変わらず、ルート設計の是非を検証できなかった。
        ここでは各輪の μ から次を作る:
          - 摩擦円: 横に使ったぶんだけ前後加速の上限が減る
          - 横力の飽和: 足りないぶんは横滑り速度 vy になり、外へ膨らむ
          - 前軸が先に飽和 → アンダー、後軸が先 → オーバー(巻き込み)
          - 左右μ差 (跨ぎ) → ヨーモーメント
          - ⑦でこぼこ: 速度比例の抵抗とヨー外乱
          - ②坂道: 重力の進行方向成分
        戻り値は接地基準の移動距離。
        """
        g = self.G
        mu_f, mu_r, mu_l, mu_rt, mu, rough = self._wheel_mu(dt)
        self._rough_frac = rough
        self._mu_now = mu
        v = self.v

        # --- 駆動輪の縦方向使用率 → その軸の横力が減る ---
        # M-05 は前輪駆動なので、前輪が加速と旋回を兼ねる。加速するほど
        # 前輪の横力の余力が減り、曲がらなくなる (FF のアンダーステア)。
        # RC の ESC ブレーキも駆動輪にしか効かないので減速側も同じ。
        # 前ステップの a_x を使うのは、a_x と横力が相互に依存して解けない
        # ため (100Hz なので 1 ステップの遅れは実質問題にならない)。
        mu_drive = mu_f if self.drive == 'front' else (
            mu_r if self.drive == 'rear' else mu)

        # --- 前後の荷重移動 ---
        # 加速すると荷重は後ろへ移る。**FF は駆動輪が前なので、加速するほど
        # 駆動輪の荷重が抜けて加速できなくなる**という負のループになる。
        # ΔW/W = a_x・h / (g・L)。drive_load_share は「静止時の」配分として扱う。
        # 質量そのものは約分されて消える (F=μmg → a=μg) が、この配分の
        # 移動量は重心高とホイールベースだけで決まるので効く。
        shift = self._a_x_prev * self.cog_h / (g * self.L)
        if self.drive == 'front':
            drive_share = self.drive_load - shift
        elif self.drive == 'rear':
            drive_share = self.drive_load + shift
        else:
            drive_share = self.drive_load
        # 荷重が完全に抜ける/全部乗ることは無いので端をクランプする
        drive_share = max(0.10, min(0.90, drive_share))
        if self.drive == 'all':
            # 4WD は全輪が駆動輪 (ESC ブレーキも 4 輪に効く)。荷重移動は駆動力の総量を変えない。
            # drive_load_share はこのとき前軸の静止荷重 = 重心位置としてだけ使う (壁の衝突の重心)。
            drive_share = 1.0

        a_x_pure = mu_drive * g * drive_share
        util_x_drive = min(1.0, abs(self._a_x_prev) / max(1e-6, a_x_pure))
        shrink = math.sqrt(max(0.0, 1.0 - util_x_drive ** 2))
        mu_f_eff = mu_f * (shrink if self.drive == 'front' else 1.0)
        mu_r_eff = mu_r * (shrink if self.drive == 'rear' else 1.0)
        if self.drive == 'all':
            mu_f_eff, mu_r_eff = mu_f * shrink, mu_r * shrink

        # --- 横方向: 要求横加速度とタイヤが出せる横加速度 ---
        yaw_rate_kin = v / self.L * math.tan(self.steer)
        a_y_req = v * yaw_rate_kin
        a_y_cap = 0.5 * (mu_f_eff + mu_r_eff) * g
        a_y_tire = max(-a_y_cap, min(a_y_cap, a_y_req))
        util_y = min(1.0, abs(a_y_req) / max(1e-6, a_y_cap))

        # --- 前後方向: 駆動輪の摩擦円の残りが使える ---
        a_cmd = (target_v - v) / self.tau
        a_x_cap = a_x_pure * math.sqrt(max(0.0, 1.0 - util_y ** 2))
        # ★ モーターの出せる力による上限。ここが無いと「重くしても速度が
        #   変わらない」モデルになる (摩擦限界 a=μg には質量が出てこないため)。
        #   実車は Jetson / バッテリー / LiDAR / プレートで素のシャーシから
        #   1kg 以上増えるので、加速側はほぼこちらが律速する。
        #   減速は ESC ブレーキ + 転がり抵抗なので、この上限は掛けない。
        a_motor = self.motor_force / max(0.1, self.mass)
        a_x_cap_accel = min(a_x_cap, a_motor)
        a_x = max(-a_x_cap, min(a_x_cap_accel, a_cmd))
        # ★ 制動中に前後＋横の要求が摩擦円を超えたら、横優先をやめて要求を同じ比で縮める
        #   (楕円の飽和)。横優先のままだと、旋回で横が限界に張り付くと util_y=1 → a_x_cap=0 で
        #   ブレーキが全く効かず、一定速度のまま外へ膨らんで壁に当たる (坂道ヘアピン出口の正面衝突)。
        #   実車は滑っているタイヤの摩擦が滑る向きに働くので、ブレーキを掛ければ減速し、そのぶん曲がらなくなる。
        if a_cmd < 0.0 and not stuck:
            a_y_lim = 0.5 * (mu_f + mu_r) * g
            r = math.hypot(a_cmd / max(1e-6, a_x_pure), a_y_req / max(1e-6, a_y_lim))
            if r > 1.0 and a_cmd / r < a_x:
                a_x = a_cmd / r
                a_y_tire = a_y_req / r
        self._a_x_prev = a_x
        # 重力と転がり抵抗はグリップと無関係にかかる
        self._pitch = self._slope_pitch()
        a_x += -g * math.sin(self._pitch)
        if rough > 0.0:
            a_x -= self.rough_drag * rough * v
        if stuck:
            a_x = -v / max(1e-3, self.tau)

        if self.debug_motion:
            self._dbg_motion(target_v, v, a_cmd, a_x_pure, a_x_cap, util_y,
                             mu_drive, a_x)

        # --- ヨー: 実際に曲がれる量 ---
        yaw_rate = a_y_tire / max(0.15, abs(v)) * (1.0 if v >= 0 else -1.0)
        if abs(v) < 0.15:
            yaw_rate = yaw_rate_kin
        # 後軸のほうが先に飽和したら巻き込む (オーバーステア)。
        # 前輪駆動では前軸の余力が先に減るので、通常はこちらは成立せず
        # アンダーステア側に出る。
        if abs(a_y_req) > mu_r_eff * g and mu_r_eff < mu_f_eff:
            over = (abs(a_y_req) - mu_r_eff * g) / max(1e-6, mu_r_eff * g)
            yaw_rate += math.copysign(min(2.0, over) * 0.6, a_y_req)

        # --- 左右μ差 (跨ぎ) によるヨーモーメント ---
        # 片輪あたりの前後力 (加速度換算 |a_x|/2) が弱い側の限界 μg/2 を
        # 超えると、その分だけ左右で押す力に差が出てヨーモーメントになる。
        # M = m・Δa・(トレッド/2)、Iz ≈ m(l²+w²)/12。係数は車体寸法から出す
        # (self.yaw_split_k)。
        # 一次遅れにしてあるのは、車が回り始めるとタイヤに横滑り角がついて
        # 戻す力が出るため (そのまま積分するとスピンし続けてしまう)。
        mu_weak, mu_strong = min(mu_l, mu_rt), max(mu_l, mu_rt)
        cap_weak = mu_weak * g / 2.0
        a_x_side = abs(a_x) / 2.0
        yaw_acc_split = 0.0
        if a_x_side > cap_weak and mu_strong > mu_weak:
            d_a = min(a_x_side - cap_weak, (mu_strong - mu_weak) * g / 2.0)
            side = 1.0 if mu_l > mu_rt else -1.0     # グリップの高い側
            # 加速中は高μ側が強く押して逆へ、減速中は高μ側が引いて同じ側へ
            yaw_acc_split = (-side * math.copysign(1.0, a_x)
                             * self.yaw_split_k * d_a)
        self._yaw_split += (yaw_acc_split - self._yaw_split / 0.12) * dt
        yaw_rate += self._yaw_split

        # --- 壁接触で受けた回転 (前ステップの衝撃。減衰しながら残る) ---
        if self._wall_w != 0.0:
            self._wall_w *= max(0.0, 1.0 - dt / self.wall_w_tau)
            if abs(self._wall_w) < 1e-4:
                self._wall_w = 0.0
            yaw_rate += self._wall_w

        # --- ⑦でこぼこのヨー外乱 (有色雑音) ---
        if rough > 0.0:
            self._rough_w = 0.85 * self._rough_w + float(self.rng.normal(
                0.0, self.rough_yaw_noise)) * rough * min(1.0, abs(v))
            yaw_rate += self._rough_w
        else:
            self._rough_w *= 0.7

        # --- 横滑り: タイヤが出せなかったぶんが車体を外へ流す ---
        # ヨーレートを頭打ちにした時点で「曲がれない」ぶんの大半は表現できて
        # いるので、ここは残りの一部 (slide_share) だけを横滑りに回す。
        # 全部足すと二重計上になり、低μ路で不自然に横っ飛びする。
        a_slide = (a_y_req - a_y_tire) * self.slide_share
        self.vy -= a_slide * dt              # 曲がる向きと逆 = 外側へ
        damp = self.slide_damp * mu * g * dt
        if abs(self.vy) <= damp:
            self.vy = 0.0
        else:
            self.vy -= math.copysign(damp, self.vy)

        # --- スピン注入 (検証用) ---
        if self.sim_time < self._spin_until:
            yaw_rate += self._spin_w

        # --- 積分 ---
        self.v = v + a_x * dt
        if not self.armed:
            self.v = max(0.0, self.v)
        self.yaw_rate = yaw_rate
        self.yaw += yaw_rate * dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.v * c - self.vy * s) * dt
        self.y += (self.v * s + self.vy * c) * dt
        self._a_long = a_x

        # --- 壁の剛体衝突 ---
        if self.wall_collision:
            self._resolve_wall_contact(dt)

        # --- 車輪スリップ率 (オドメトリに乗る誤差) ---
        util_x = abs(a_cmd) / max(1e-6, a_x_pure)
        self._slip_ratio = min(0.9,
                               self.slip_elastic * min(1.0, util_x) ** 2
                               + self.slip_runaway * max(0.0, util_x - 1.0))
        self._a_lat = a_y_tire
        return math.hypot(self.v, self.vy) * dt * (1.0 if self.v >= 0 else -1.0)

    # =================================================================
    def _nearest_walls(self, px, py):
        """各点 (配列) から最も近い壁までの距離と、壁から点へ向く単位法線。"""
        w = self.segs
        x0, y0, x1, y1 = w[:, 0], w[:, 1], w[:, 2], w[:, 3]
        dx, dy = x1 - x0, y1 - y0
        L2 = np.where(dx * dx + dy * dy < 1e-12, 1e-12, dx * dx + dy * dy)
        px = np.asarray(px, float)[:, None]
        py = np.asarray(py, float)[:, None]
        t = np.clip(((px - x0) * dx + (py - y0) * dy) / L2, 0.0, 1.0)
        qx, qy = x0 + t * dx, y0 + t * dy
        ex, ey = px - qx, py - qy
        d = np.hypot(ex, ey)
        i = np.argmin(d, axis=1)
        rows = np.arange(len(i))
        dmin = d[rows, i]
        nx, ny = ex[rows, i], ey[rows, i]
        nrm = np.where(dmin < 1e-9, 1.0, dmin)
        return dmin, nx / nrm, ny / nrm, i

    def _crossed_fix(self, px, py, dist, nx, ny, idx):
        """円の中心が壁の線を越えていたら、法線を元の側へ向け直す。

        最寄り点からの法線は、中心が線を越えた瞬間に向こう側を向く。そのまま
        押し戻すと壁の向こうへ押し出され、壁を通り抜けた (9/27 夜、トンネル
        出口とスタート付近の下の壁)。前のステップの中心が線のどちら側に
        いたかで向きを決め、越えていたら食い込みを 半径 + 距離 とする。
        """
        prev = getattr(self, '_disc_prev', None)
        pen = self.wall_r - dist
        if prev is None or len(prev) != len(px):
            return pen, nx, ny
        w = self.segs
        for k in range(len(px)):
            x0, y0, x1, y1 = w[idx[k]]
            ex, ey = x1 - x0, y1 - y0
            cur = ex * (py[k] - y0) - ey * (px[k] - x0)
            old = ex * (prev[k][1] - y0) - ey * (prev[k][0] - x0)
            if cur * old < 0.0 and dist[k] < self.wall_r:
                nx[k], ny[k] = -nx[k], -ny[k]
                pen[k] = self.wall_r + dist[k]
        return pen, nx, ny

    def _resolve_wall_contact(self, dt):
        """
        壁を剛体として扱う (2026-09-27)。

        車体の 3 ディスクのどれかが壁に食い込んでいたら、
          1. 車体ごと法線方向へ押し戻す (位置の補正)
          2. 接触点の法線速度が壁へ向いていれば、それを消す衝撃を与える
             (反発係数 wall_restitution。既定 0 = 法線速度を 0 に)
          3. 同じ接触点で接線速度をクーロン摩擦 |J_t| ≤ μ J_n で減らす
        衝撃は重心まわりの剛体として並進と回転に配る (単位質量、Iz/m =
        (長さ²+幅²)/12)。回転は _wall_w として次ステップ以降のヨーレートに
        乗り、wall_yaw_tau_s で減衰する。壁に沿って滑る間は毎ステップ小さな
        法線衝撃が立つので、摩擦がそのぶん接線速度を削り続ける。
        失った速度は _imu_dv に積み、/imu/data_raw の加速度として現れる。
        """
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        v0, vy0 = self.v, self.vy
        offs = self.wall_offsets
        px = [self.x + c * d for d in offs]
        py = [self.y + s * d for d in offs]
        dist, nx, ny, idx = self._nearest_walls(px, py)
        pen, nx, ny = self._crossed_fix(px, py, dist, nx, ny, idx)
        if not np.any(pen > 0.0):
            if self._wall_contact:
                self._wall_contact = False
            self._disc_prev = list(zip(px, py))
            return

        k_i = max(1e-6, (self.veh_len ** 2 + (2.0 * self.half_w) ** 2) / 12.0)
        x_cg = self.L * self.drive_load             # 後軸から見た重心位置
        w = self.yaw_rate
        # 重心の速度 (剛体: V_cg = V_base + w × r_cg)
        vbx, vby = v0 * c - vy0 * s, v0 * s + vy0 * c
        rcx, rcy = x_cg * c, x_cg * s
        vcx, vcy = vbx - w * rcy, vby + w * rcx
        vn_first = 0.0
        for _ in range(3):                          # 逐次衝撃法 (複数ディスク)
            for k, d in enumerate(offs):
                if pen[k] <= 0.0:
                    continue
                n_x, n_y = float(nx[k]), float(ny[k])
                # 1. 押し戻し (車体ごと)
                self.x += n_x * pen[k]
                self.y += n_y * pen[k]
                # 2. 接触点の速度と法線衝撃
                p_x, p_y = self.x + c * d, self.y + s * d
                rx, ry = p_x - (self.x + rcx), p_y - (self.y + rcy)
                vpx, vpy = vcx - w * ry, vcy + w * rx
                vn = vpx * n_x + vpy * n_y
                if vn < 0.0:
                    if vn_first == 0.0:
                        vn_first = vn
                    rn = rx * n_y - ry * n_x
                    jn = -(1.0 + self.wall_e) * vn / (
                        1.0 + self.wall_couple * rn * rn / k_i)
                    vcx += jn * n_x
                    vcy += jn * n_y
                    w += self.wall_couple * rn * jn / k_i
                    # 3. クーロン摩擦
                    t_x, t_y = -n_y, n_x
                    vpx, vpy = vcx - w * ry, vcy + w * rx
                    vt = vpx * t_x + vpy * t_y
                    rt = rx * t_y - ry * t_x
                    jt = -vt / (1.0 + self.wall_couple * rt * rt / k_i)
                    jt = max(-self.wall_mu * jn, min(self.wall_mu * jn, jt))
                    vcx += jt * t_x
                    vcy += jt * t_y
                    w += self.wall_couple * rt * jt / k_i
            # 押し戻した後の食い込みを取り直す
            px = [self.x + c * d for d in offs]
            py = [self.y + s * d for d in offs]
            dist, nx, ny, idx = self._nearest_walls(px, py)
            pen, nx, ny = self._crossed_fix(px, py, dist, nx, ny, idx)
            if not np.any(pen > 1e-4):
                break
        self._disc_prev = list(zip(px, py))

        # 重心速度 → 後軸 (base_link) の速度に戻す
        vbx, vby = vcx + w * rcy, vcy - w * rcx
        self.v = vbx * c + vby * s
        self.vy = -vbx * s + vby * c
        dw = w - self.yaw_rate
        self._wall_w += dw
        self.yaw_rate = w
        self._imu_dv[0] += self.v - v0
        self._imu_dv[1] += self.vy - vy0
        if not self._wall_contact:
            self._wall_contact = True
            if vn_first >= 0.0:
                return                    # 壁に触れているだけ (後退中など)。衝突には数えない
            self._wall_hits += 1
            self._wall_hit_vn_max = max(self._wall_hit_vn_max, -vn_first)
            self.get_logger().info(
                f"壁接触 #{self._wall_hits}: v={v0:.2f} m/s 法線速度 {-vn_first:.2f} m/s"
                f" → v={self.v:.2f} (x={self.x:.2f}, y={self.y:.2f})",
                throttle_duration_sec=0.5)

    # =================================================================
    def step(self):
        # --- 1 ステップの時間 ---
        dt = self.dt
        if self.realtime:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self._last_step_t is not None:
                dt = now - self._last_step_t
                if dt > self.max_step_dt:
                    # 追いつけていない。積分が粗くなりすぎないよう頭打ちにする
                    # (この場合だけシム時間が実時間から遅れる)
                    if now - self._lag_warned > 5.0:
                        self.get_logger().warn(
                            f"シムが実時間に追いつけていません "
                            f"(dt={dt*1000:.0f}ms > {self.max_step_dt*1000:.0f}ms)")
                        self._lag_warned = now
                    dt = self.max_step_dt
                dt = max(dt, 1e-4)
            self._last_step_t = now
        self.sim_time += dt
        self._dbg_steps += 1

        # --- スタックを注入して脱出動作を検証する ---
        if self._stuck_xy is not None and self.sim_time >= self._stuck_xy[2] \
                and math.hypot(self.x - self._stuck_xy[0], self.y - self._stuck_xy[1]) < 0.20:
            self.stuck_at = self.sim_time
            self.get_logger().warn(f'スタック注入 @({self.x:.2f},{self.y:.2f}) t={self.sim_time:.1f}')
            self._stuck_xy = None
        if self._spin_xy is not None and self.sim_time >= self._spin_xy[2] \
                and math.hypot(self.x - self._spin_xy[0], self.y - self._spin_xy[1]) < 0.30:
            ang, dur = self._spin_xy[3], max(0.05, self._spin_xy[4])
            self._spin_w = ang / dur
            self._spin_until = self.sim_time + dur
            self.v *= 0.3
            self.get_logger().warn(f'スピン注入 @({self.x:.2f},{self.y:.2f}) {math.degrees(ang):.0f} 度 / {dur:.1f} s')
            self._spin_xy = None
        # 向きの飛び (検証用、✎ 2026-09-28): 実際の向きだけを一瞬で回し、ジャイロには出さない。
        # 自己位置の推定の向きがちょうど角度ぶんずれた状態を作り、取り直しで戻れるかを見る
        if self._pos_kick is not None and self.sim_time >= self._pos_kick[2] \
                and math.hypot(self.x - self._pos_kick[0], self.y - self._pos_kick[1]) < 0.30:
            self.x += self._pos_kick[3]
            self.y += self._pos_kick[4]
            self.get_logger().warn(f'位置の飛び注入 → ({self.x:.2f},{self.y:.2f}) (車輪・IMU には出さない)')
            self._pos_kick = None
        if self._yaw_kick is not None and self.sim_time >= self._yaw_kick[2] \
                and math.hypot(self.x - self._yaw_kick[0], self.y - self._yaw_kick[1]) < 0.30:
            self.yaw = math.atan2(math.sin(self.yaw + math.radians(self._yaw_kick[3])),
                                  math.cos(self.yaw + math.radians(self._yaw_kick[3])))
            self.get_logger().warn(f'向きの飛び注入 @({self.x:.2f},{self.y:.2f}) {self._yaw_kick[3]:+.0f} 度 (ジャイロには出さない)')
            self._yaw_kick = None
        stuck = (self.stuck_at > 0.0
                 and self.stuck_at <= self.sim_time < self.stuck_at + self.stuck_dur)

        if (self.cmd_timeout > 0.0 and self._cmd_t is not None and not self._cmd_stale
                and time.monotonic() - self._cmd_t > self.cmd_timeout):
            self._cmd_stale = True
            self.cmd_throttle = 0.0
            self.get_logger().warn(f'指令が {self.cmd_timeout:.1f} s 来ない: スロットルを 0 に (失効)')
        thr_eff = self.cmd_throttle
        if self.rpm_model or self.rear_ir:
            thr_eff = min(thr_eff, self.rpm_model_max_thr)
        if self.rear_ir and self._guard_out is not None:
            thr_eff = self._guard_out[0]      # アクセルを切っている (WheelStopGuard)
        # arduino_bridge.py の rpm_model と同じ式 (実機 10/10 の床の実測)
        thr_real = thr_eff if self.armed else 0.0
        if thr_real > 0.0:
            if self.real_curve is not None:
                v_real = max(0.0, min(self.real_map[2], float(np.interp(thr_real, *self.real_curve))))
            else:
                v_real = max(0.0, min(self.real_map[2], self.real_map[0] * (thr_real - self.real_map[1])))
        else:
            v_real = -max(0.0, min(0.6, 1.5 * (-thr_real - 0.08)))
        # ブリッジと同じ見積もり (舵は上限で切った指令)
        self._model_v = self._model.step(
            thr_real, max(-self.steer_limit, min(self.steer_limit, self.cmd_steer)) if self.armed else 0.0, dt)
        db = self.db_rev if thr_eff < 0.0 else self.db_fwd
        if db > 0.0:
            thr_eff = 0.0 if abs(thr_eff) < db else math.copysign((abs(thr_eff) - db) / (1.0 - db), thr_eff)
        target_v = 0.0 if not self.armed else thr_eff * self.max_speed
        if self.throttle_map == 'real':
            target_v = v_real
        elif self.throttle_map == 'esc':
            target_v = self.v + self._esc_accel(thr_real, v_real, dt) * self.tau
        if stuck:
            target_v = 0.0

        self.steer = self._steer_actual(dt)
        ds_ground = self._integrate_motion(dt, target_v, stuck)

        # 車輪はグリップの使用率だけ空転し、オドメトリが多めに出る
        prog = self.course.progress(self.x, self.y)      # 1 刻みに 1 回 (下の矢印の周回判定でも使う)
        gim = self.course.gimmick_at(prog)
        slip = self._slip_ratio
        if stuck:
            slip = 0.9        # 空転している状態
            ds_wheel = 0.02 * dt
        else:
            if self.brake_slip_under and self._a_x_prev < 0.0:
                ds_wheel = ds_ground * (1.0 - slip)
            else:
                ds_wheel = ds_ground / max(1e-6, (1.0 - slip))

        self.distance += abs(ds_ground)
        if self.rpm_model:
            ds_wheel = self._model_v * dt          # パルスは無い。スロットルからの見積もりだけ
        if self.rear_ir:
            self._count_bands(0.0 if stuck else ds_ground - self.yaw_rate * self.wheel_y_true * dt, thr_real, dt)
        self._ds_wheel_pending += ds_wheel       # 配信までの全ステップを足す
        self._gimmick = gim
        self._slip = slip

        # --- 周回をまたいだら矢印信号を引き直す (本番は毎周指示が変わる) ---
        if self.arrow_random and self.arrow_each_lap:
            prev = getattr(self, '_prev_prog', prog)
            if prev > 0.8 and prog < 0.2:       # 1周した
                new_dir = (3 - self.arrow_dir) if self.arrow_alternate else int(self.rng.integers(1, 3))
                if new_dir != self.arrow_dir:
                    self.arrow_dir = new_dir
                self.get_logger().info(
                    f"矢印信号を更新: {_ARROW_DIR_NAMES[self.arrow_dir]}")
            self._prev_prog = prog

        self._update_opponent(dt)

        if self.lidar_rolling:
            h = self._pose_hist
            if h and math.hypot(self.x - h[-1][1], self.y - h[-1][2]) > 0.3:
                h.clear()                                   # 置き直し
            h.append((self.get_clock().now().nanoseconds * 1e-9, self.x, self.y, self.yaw))
        while self._scan_q and self._scan_q[0][0] <= time.monotonic():
            m = self._scan_q.popleft()[1]
            m.header.stamp = self.get_clock().now().to_msg()     # 届いた時刻で刻む (ドライバと同じ)
            self.pub_scan.publish(m)

        self.publish_odom()

    # -----------------------------------------------------------------
    def _esc_accel(self, thr, v_ss, dt):
        """throttle_map: esc。スロットルと今の速度から、車が出そうとする前後加速度 (摩擦の上限は _integrate_motion)。"""
        e = self.esc
        v = self.v
        # FW v3.6 の後退シーケンス (回転センサなし): 前進のあとの後退指令は esc_reverse_delay_s のあいだブレーキとして出し、
        # 中立を挟んでから後退になる。途中で取り下げるとやり直し。一度後退に入れば、次に前進を出すまでは待ちなし
        if thr > 0.0625:
            self._esc_last_fwd, self._neg_thr_t = True, 0.0
        elif thr < -0.0625:
            self._neg_thr_t += dt
            if self._neg_thr_t >= e['reverse_delay_s']:
                self._esc_last_fwd = False
        else:
            self._neg_thr_t = 0.0
        coast = e['coast_c0'] + e['coast_c1'] * abs(v)
        drag = e['steer_drag_gain'] * max(0.0, abs(math.tan(self.steer)) / self.L - e['steer_drag_kappa0'])
        if thr > 0.0:
            a = min(e['accel_max'], (v_ss - v) / e['tau_s'])
            if abs(v) < 0.03 and (thr < e['breakaway_throttle'] or a <= drag):
                return -v / self.tau                     # 動き出せない (弱いスロットル・舵を大きく切ったまま)
            return (max(a, -coast) if v > 0.0 else a) - (drag if v > 0.0 or a > drag else 0.0)
        if v > 0.05:
            return -(coast + drag + e['brake_gain'] * (-thr))   # 惰行・ブレーキ
        if thr < -0.08 and not self._esc_last_fwd:
            return (v_ss - v) / self.tau                 # 後退 (v_ss は負)
        return -v / self.tau                             # 止まったまま

    def _steer_actual(self, dt):
        """舵の指令 → 実際の前輪の舵角相当。上限・むだ時間・曲率の表・一次遅れ (どれも既定では無効)。"""
        cmd = max(-self.steer_limit, min(self.steer_limit, self.cmd_steer))
        if self.steer_delay > 0.0:
            q = self._steer_q
            if q and q[-1][0] > self.sim_time:   # /odom/reset で時刻が巻き戻った
                q.clear()
            q.append((self.sim_time, cmd))
            while len(q) > 1 and q[1][0] <= self.sim_time - self.steer_delay:
                q.popleft()
            cmd = q[0][1]
        if self.steer_backlash > 0.0:
            h = 0.5 * self.steer_backlash
            self._steer_play = min(cmd + h, max(cmd - h, self._steer_play))
            cmd = self._steer_play
        if self.steer_curve is not None:
            ang = math.atan(float(np.interp(cmd, *self.steer_curve)) * self.L)
        else:
            ang = cmd * self.max_steer
        if self.steer_tau > 0.0:
            return self.steer + min(1.0, dt / self.steer_tau) * (ang - self.steer)
        return ang

    # -----------------------------------------------------------------
    def _update_opponent(self, dt=None):
        """仮想他車をコースに沿って前進させ、真値ベースの相対量を更新する。"""
        self._opp_rel = None
        if not self.spawn_opp:
            return

        dt = self.dt if dt is None else dt
        own_s, _, _ = self.course.nearest(self.x, self.y)
        total = self.course.total_length
        if self.opp_s is None:
            self.opp_s = (own_s + self.opp_lead) % total

        # 決勝並みの速さ: コーナーで遅く直線で速い配分 (race_pace.py)
        if self.opp_lap > 0.0:
            if self.opp_profile is None:
                from race_pace import for_lap
                _, _, v, _ = for_lap(self.course.center, self.opp_lap)
                self.opp_profile = v
            v = self.opp_profile
            self.opp_speed = float(v[int(self.opp_s / total * len(v)) % len(v)])

        # 他車を弧長方向へ前進
        self.opp_s = (self.opp_s + self.opp_speed * dt) % total

        # 車間 (弧長差, 周回ラップを考慮)
        gap = (self.opp_s - own_s) % total
        if gap > total / 2.0:
            gap -= total   # 後方にいる場合は負

        # 他車のワールド座標 (コース中心線 + 横オフセット)
        idx = int(np.searchsorted(self.course.cum_len, self.opp_s % total))
        idx = min(idx, len(self.course.center) - 1)
        ox, oy = self.course.center[idx]
        # 中心線の法線方向に横オフセット
        i2 = min(idx + 1, len(self.course.center) - 1)
        tx = self.course.center[i2][0] - self.course.center[idx][0]
        ty = self.course.center[i2][1] - self.course.center[idx][1]
        tn = math.hypot(tx, ty) or 1.0
        nx, ny = -ty / tn, tx / tn
        ox += self.opp_lat * nx
        oy += self.opp_lat * ny

        # 自車 base_link 座標へ変換
        dx, dy = ox - self.x, oy - self.y
        lx = dx * math.cos(-self.yaw) - dy * math.sin(-self.yaw)
        ly = dx * math.sin(-self.yaw) + dy * math.cos(-self.yaw)

        self._opp_world = (ox, oy, math.atan2(ty, tx))
        # 検証用: 相手の真の位置と、自車との中心間距離 [x, y, yaw, 距離]
        m = Float64MultiArray()
        m.data = [float(ox), float(oy), float(self._opp_world[2]), float(math.hypot(dx, dy))]
        self.pub_opp_pose.publish(m)
        self._opp_rel = {
            'gap': gap, 'lx': lx, 'ly': ly,
            'ahead': gap > 0.0 and lx > 0.0,
        }

    # =================================================================
    def publish_odom(self):
        # 物理は毎ステップ進めるが、配信は odom_rate_hz に間引く。
        # 次回時刻を period ずつ進める (sim_time で上書きすると、刻みの
        # 端数ぶん毎回遅れて実効レートが指定値を下回る)。
        # sim_time が巻き戻った場合の保険。呼び出し元が戻し忘れても
        # 配信が止まりっぱなしにならないようにする (止まると下流からは
        # 「車が消えた」ように見え、原因の特定が非常に難しい)。
        if self._t_odom_pub > self.sim_time:
            self._t_odom_pub = self.sim_time
            self._t_slow_pub = self.sim_time
        if self.sim_time - self._t_odom_pub < self.odom_period:
            return
        self._t_odom_pub += self.odom_period
        if self.sim_time - self._t_odom_pub > 2.0 * self.odom_period:
            self._t_odom_pub = self.sim_time      # 大きく遅れたら追従し直す
        slow = (self.sim_time - self._t_slow_pub) >= self.slow_period
        if slow:
            self._t_slow_pub += self.slow_period
            if self.sim_time - self._t_slow_pub > 2.0 * self.slow_period:
                self._t_slow_pub = self.sim_time
        stamp = self.get_clock().now().to_msg()
        q = (math.cos(self.yaw / 2), 0.0, 0.0, math.sin(self.yaw / 2))

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = Quaternion(w=q[0], x=q[1], y=q[2], z=q[3])
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.yaw_rate
        self.pub_odom_truth.publish(odom)
        if self.pub_odom is not None:
            self.pub_odom.publish(odom)

        # 走行距離は積算値なので低レートで足りる (購読は3ノード)
        if slow:
            d = Float64()
            d.data = self.distance
            self.pub_dist_truth.publish(d)
            if self.pub_dist is not None:
                self.pub_dist.publish(d)
            self._pub_f(self.pub_simtime, self.sim_time)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = Quaternion(w=q[0], x=q[1], y=q[2], z=q[3])
        if self.truth_topics:
            self.tf.sendTransform(t)       # odom→base_link は実機では odometry_node が出す
        if self.pub_render is not None:
            self._publish_render_state(stamp)

        if self.truth_topics:
            self._pub_f(self.pub_yaw, self.yaw)   # 実機は imu_filter_node が推定する
        # ジャイロにはバイアスとノイズを載せる。積分だけでは必ずずれるので、
        # pose_fusion が地磁気でバイアスを推定できているかを検証できる。
        if self.truth_topics:
            self._pub_f(self.pub_yaw_rate,
                        self.yaw_rate + self.gyro_bias
                        + float(self.rng.normal(0, self.gyro_noise)))
            # 横加速度はタイヤが実際に出した横力 (滑っている間は頭打ちになる)
            self._pub_f(self.pub_lat, getattr(self, '_a_lat', self.v * self.yaw_rate))
        self._publish_imu(stamp)

    def _publish_imu(self, stamp):
        """sensor_msgs/Imu を実機と同じ /imu/data_raw に出す (odom レート)。"""
        t = self.sim_time
        if self._t_imu_pub is None:
            self._t_imu_pub = t
        span = max(1e-3, t - self._t_imu_pub)
        self._t_imu_pub = t
        # 衝突で失った速度は、配信間隔で平均した加速度として現れる
        a_hit_x = self._imu_dv[0] / span
        a_hit_y = self._imu_dv[1] / span
        self._imu_dv = [0.0, 0.0]
        pitch = getattr(self, '_pitch', 0.0)
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.0          # 姿勢は出さない
        msg.linear_acceleration.x = float(
            self._a_long + a_hit_x + self.G * math.sin(pitch)
            + self.rng.normal(0.0, self.accel_noise))
        msg.linear_acceleration.y = float(
            getattr(self, '_a_lat', 0.0) + a_hit_y
            + self.rng.normal(0.0, self.accel_noise))
        msg.linear_acceleration.z = float(
            self.G * math.cos(pitch) + self.rng.normal(0.0, self.accel_noise))
        # 実機の /imu/data_raw は mpu9250_node が起動時に較正したバイアスを引いた後の値。
        # 真値トピックを出さない構成では、較正で残る分 (gyro_residual_bias_dps) だけを載せる
        bias = self.gyro_bias if self.truth_topics else self.gyro_residual_bias
        msg.angular_velocity.z = float(
            self.yaw_rate + bias + self.rng.normal(0, self.gyro_noise))
        self.pub_imu.publish(msg)
        b = Bool()
        b.data = bool(self._wall_contact)
        self.pub_wall.publish(b)
        self._pub_f(self.pub_wall_hits, float(self._wall_hits))

    # =================================================================
    def publish_sensors(self):
        stamp = self.get_clock().now().to_msg()

        # --- 後方 (超音波 1 本)。LiDAR は前方マウントで後ろが死角なので、
        #     use_lidar の有無に関わらず必ず配信する。脱出の後退で使う。
        d_rear = raycast(self.segs, self.x, self.y, self.yaw + math.pi,
                         self.rear_sonar_max)
        opp = getattr(self, '_opp_rel', None)
        if opp is not None and not opp['ahead'] and abs(opp['ly']) < 0.18:
            d_rear = min(d_rear, math.hypot(opp['lx'], opp['ly']))
        self._pub_range(self.pub_sonar_rear, stamp, 'sonar_rear', d_rear,
                        self.rear_sonar_max, Range.ULTRASOUND)
        if self.rear_diag:
            # 後端の左右の角 (後軸から後ろ 0.10・横 0.09) から、真後ろ ±rear_diag_angle (左 = rl は真後ろから左回り)
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            for side, pub, frame in ((1, self.pub_tof_rl, 'tof_rl'), (-1, self.pub_tof_rr, 'tof_rr')):
                ox = self.x - 0.10 * c - side * 0.09 * s
                oy = self.y - 0.10 * s + side * 0.09 * c
                a = self.yaw + math.pi - side * self.rear_diag_ang
                d = raycast(self.segs, ox, oy, a, self.rear_diag_max)
                self._pub_range(pub, stamp, frame, d, self.rear_diag_max)

        # 測距センサ。use_lidar のときは publish_lidar が /scan から仮想 ToF を
        # 生成して同じトピックに流すので、ここでは配信しない。
        if not self.use_lidar:
            # 左右 ToF (真横), 前方超音波
            d_l = raycast(self.segs, self.x, self.y, self.yaw + math.pi / 2, 1.3)
            d_r = raycast(self.segs, self.x, self.y, self.yaw - math.pi / 2, 1.3)
            d_f = raycast(self.segs, self.x, self.y, self.yaw, 4.0)
            # 前方45度の斜めToF。ビーム経路が長いので最大距離を延ばす (2.0m)。
            DIAG_MAX = 2.0
            d_fl = raycast(self.segs, self.x, self.y, self.yaw + math.pi / 4, DIAG_MAX)
            d_fr = raycast(self.segs, self.x, self.y, self.yaw - math.pi / 4, DIAG_MAX)
            if not self._sees_wall['tof']:        # ビームが板の帯の外 (壁の下を抜ける)
                d_l = d_r = 1.3
                d_fl = d_fr = DIAG_MAX
            if not self._sees_wall['sonar']:
                d_f = 4.0

            # 前方の他車を超音波に反映 (壁より近ければ他車が返る)
            opp = getattr(self, '_opp_rel', None)
            if opp is not None and opp['ahead'] and abs(opp['ly']) < 0.18:
                d_f = min(d_f, math.hypot(opp['lx'], opp['ly']))

            self._pub_range(self.pub_tof_l, stamp, 'tof_left', d_l, 1.3)
            self._pub_range(self.pub_tof_r, stamp, 'tof_right', d_r, 1.3)
            self._pub_range(self.pub_tof_fl, stamp, 'tof_fl', d_fl, DIAG_MAX)
            self._pub_range(self.pub_tof_fr, stamp, 'tof_fr', d_fr, DIAG_MAX)
            self._pub_range(self.pub_sonar, stamp, 'sonar_front', d_f, 4.0,
                            Range.ULTRASOUND)

        ds = self._ds_wheel_pending
        self._ds_wheel_pending = 0.0
        if self.rear_ir:
            n, dt = self._band_n, self._rear_dt
            ds = self._rear.step(n, self._rear_thr, self.yaw_rate + self.gyro_bias, dt,
                                 self._guard_out is not None and self._guard_out[1])
            self._band_n, self._rear_dt, self._rear_v = 0, 0.0, self._rear.v
            old = self._guard.state
            out = self._guard.step(n, min(self.cmd_throttle, self.rpm_model_max_thr) if self.armed else 0.0, self._rear, dt)
            self._guard_out = out if self._guard.state != self._guard.OK else None
            if self._guard.state != old:
                self.get_logger().warn(f'後輪センサ: {old} → {self._guard.state} (t={self.sim_time:.1f}, v={self.v:.2f})')
        m = Float32()
        if self.pulse_coast and abs(self.cmd_throttle) < 0.05:
            ds = 0.0                                   # 惰行中はパルスが出ない (実機の疑い)
        # 前回の配信からの走行距離 (実機の arduino_bridge と同じ約束)。車輪速の縮尺の誤りも (自己位置が使うのはこちら)
        # ✎ 2026-12-27: 直前の 1 ステップ × 5 を出していた。カメラの描画でステップの間隔が乱れると距離が狂い、
        #   融合が空転と見て (真の滑り 0.02 に推定 0.4〜0.6)、滑りやすい路面として減速していた
        m.data = float(ds * self.wheel_scale)
        self.pub_wheel.publish(m)

        st = VehicleStatus()
        st.header.stamp = stamp
        st.armed = self.armed
        st.tof_left_ok = True
        st.tof_right_ok = True
        st.sonar_ok = True
        st.rpm_ok = True
        slip = getattr(self, '_slip', 0.0)
        if self.brake_slip_under and self._a_x_prev < 0.0:
            st.wheel_speed_mps = float(self.v * (1.0 - slip))      # 制動中は車輪が遅くなる
        else:
            st.wheel_speed_mps = float(self.v / max(1e-6, 1.0 - slip))
        if self.rear_ir:
            st.wheel_speed_mps = float(self._rear_v)
            st.rpm_ok = self._guard.state != self._guard.FAULT
        st.wheel_speed_mps *= self.wheel_scale
        st.link_hz = 60.0
        self.pub_status.publish(st)

        if self.truth_topics:              # 実機は lane_detector がカメラ画像 (BEV 位相相関) から推定する
            self._pub_f(self.pub_gs, self.v)

        if self.pub_mag_on:
            self._publish_mag(stamp)

        # 振動とピッチ (運動モデルから出す)。
        # 振動は「でこぼこに乗っている車輪の割合 x 速度」で決まる。止まって
        # いれば揺れないので、surface_estimator が速度を見ずに判定していると
        # ここで露見する (実機と同じ)。
        gim = getattr(self, '_gimmick', None)
        rough = getattr(self, '_rough_frac', 0.0)
        vib = 0.4 + 3.2 * rough * min(1.0, abs(self.v) / 1.5)
        if self.truth_topics:              # 実機は imu_filter_node が /imu/data_raw から出す
            self._pub_f(self.pub_vib, vib + float(self.rng.normal(0, 0.1)))
            self._pub_f(self.pub_pitch, getattr(self, '_pitch', 0.0))
        self._pub_f(self.pub_mu, getattr(self, '_mu_now', 0.85))
        self._pub_f(self.pub_sideslip, self.vy)
        self._pub_f(self.pub_wslip, self._slip_ratio)

        if self.use_camera and getattr(self, '_cam_brightness', None) is not None:
            # 合成カメラを回しているときは、実際に描いた画像の平均輝度を出す
            self._pub_f(self.pub_bright, self._cam_brightness)
        elif self.truth_topics:
            # カメラなしで区間の真値から作る明るさは実機に無い (実機は camera_node の画像から)
            bright = 25.0 if gim == 'TUNNEL' else 130.0
            if gim == 'LIGHT_DISTURB':
                bright = 130.0 + 60.0 * math.sin(self.sim_time * 6.0)
            self._pub_f(self.pub_bright, bright)

        if self.spawn_opp and self.pub_opp_info:
            self._publish_opponent_info(stamp)

    def _publish_opponent_info(self, stamp):
        """真値ベースで /opponent_info を publish (opponent_detector の代替)。"""
        m = OpponentInfo()
        m.header.stamp = stamp
        m.header.frame_id = 'base_link'
        opp = getattr(self, '_opp_rel', None)

        # コリドー半幅 (中心線からの走行可能幅の半分)
        half = self.course.half
        if opp is None or not opp['ahead'] or opp['lx'] > 1.2:
            m.detected = False
            m.stable_detected = False
            self.pub_opp.publish(m)
            return

        lx, ly = opp['lx'], opp['ly']
        m.detected = True
        m.stable_detected = True
        m.stable_count = 10
        m.confidence = 0.9
        m.distance_m = float(math.hypot(lx, ly))
        m.bearing_rad = float(math.atan2(ly, max(0.05, lx)))
        m.lateral_offset_m = float(ly)
        m.opponent_width_m = 0.2
        # 他車の左右の空き = コリドー半幅から他車の端までの距離。
        # ly は他車の横位置(+左)。左の空き = 左壁(+half) - 他車左端。
        m.gap_left_m = float(max(0.0, (half - ly) - 0.1))
        m.gap_right_m = float(max(0.0, (half + ly) - 0.1))
        closing = self.v - self.opp_speed
        m.closing_speed_mps = float(closing)
        m.rel_speed_mps = float(self.opp_speed)
        if ly > 0.06:
            m.rel_position = OpponentInfo.RELPOS_LEFT
        elif ly < -0.06:
            m.rel_position = OpponentInfo.RELPOS_RIGHT
        else:
            m.rel_position = OpponentInfo.RELPOS_AHEAD
        self.pub_opp.publish(m)

    # =================================================================
    # 合成カメラ (非魚眼ピンホール投影)
    # =================================================================
    def _arrow_gate_position(self):
        """
        ⑥矢印標識 (LED 掲示板) の中心の世界座標 (x,y,z)。

        走行ラインの上ではなく、狭い道をまたぐ門型フレームの中央に来る
        (course.ARROW_SIGN)。支柱は左右の紅白の板のすぐ外側に立つので、
        掲示板の中心は道の中央 = 仕切りの真上になる。
        """
        s = ARROW_SIGN
        y0, y1 = s['post_y']
        return np.array([s['x'], (y0 + y1) / 2.0,
                         s['board_z0'] + s['board_h'] / 2.0])

    def _cam_basis(self):
        """カメラ姿勢: 車の yaw ＋ 下向き pitch。x=右, y=下, z=前 の正規直交基底。"""
        psi, phi = self.yaw, self.cam_pitch
        z = np.array([math.cos(psi) * math.cos(phi),
                      math.sin(psi) * math.cos(phi), -math.sin(phi)])
        x = np.array([math.sin(psi), -math.cos(psi), 0.0])
        y = np.cross(z, x)                      # 下向き
        C = np.array([self.x, self.y, self.cam_hm])
        return C, x, y, z

    def _project(self, pts):
        """世界点(Nx3) → 画像座標(Nx2) と カメラ前方深さ zc(N)。"""
        C, xh, yh, zh = self._cam_basis()
        v = np.asarray(pts, float) - C
        zc = v @ zh
        safe = np.where(np.abs(zc) < 1e-6, 1e-6, zc)
        u = self.cam_cx + self.cam_f * (v @ xh) / safe
        w = self.cam_cy + self.cam_f * (v @ yh) / safe
        return np.stack([u, w], axis=1), zc

    def _horizon_row(self):
        """地平線(遠方の地面)の画像行。上=背景, 下=カーペットで塗り分けるのに使う。"""
        far = np.array([[self.x + 500.0 * math.cos(self.yaw),
                         self.y + 500.0 * math.sin(self.yaw), 0.0]])
        uv, zc = self._project(far)
        if zc[0] <= 0:
            return self.cam_h // 3
        return int(np.clip(uv[0, 1], 0, self.cam_h))

    # -----------------------------------------------------------------
    # 赤白ウォールとカーペット
    # -----------------------------------------------------------------
    def _build_wall_tiles(self):
        """
        壁線分を描画用のタイルに刻んでおく (描画のたびに刻まないため)。

        色は course.WALL_COLORS (レギュレーション p.24 の図面から読んだ
        板ごとの色) を引き継ぐ。実物は赤板・白板を 1 枚ずつ並べたもので、
        1 枚の板が赤白に塗り分けられているわけではない。
        """
        a, b, jit, col = [], [], [], []
        colors = getattr(self.course, 'wall_colors', None)
        for i, (x0, y0, x1, y1) in enumerate(self.segs):
            c = 0 if (colors is not None and i < len(colors)
                      and colors[i] == 'red') else 1
            length = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(round(length / self.wall_tile)))
            for k in range(n):
                t0, t1 = k / n, (k + 1) / n
                a.append((x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0))
                b.append((x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1))
                # 板ごとの汚れ/日焼けのばらつき (検出器を一様色に頼らせない)
                jit.append(1.0 + 0.05 * math.sin(7.1 * i + 2.3 * k))
                col.append(c)
        self.wall_a = np.array(a, float)
        self.wall_b = np.array(b, float)
        self.wall_jit = np.array(jit, float)
        self.wall_col = np.array(col, int)      # 0=赤板 / 1=白板
        self.wall_mid = (self.wall_a + self.wall_b) / 2.0

    def _draw_walls(self, img):
        """
        ウォールを板ごとの四角形として遠い順に描く (画家のアルゴリズム)。

        色はレギュレーションどおり板ごとの単色 (赤板 / 白板)。
        lane_detector は赤(HSV)と白(HSV)を別々に壁として拾うので、
        どちらも画面に出ることが sim 検証の前提になる。
        """
        cv2 = self.cv2
        C, xh, yh, zh = self._cam_basis()

        # 近傍の板だけに絞る
        d2 = np.sum((self.wall_mid - np.array([self.x, self.y])) ** 2, axis=1)
        sel = np.where(d2 < self.render_range ** 2)[0]
        if sel.size == 0:
            return
        A, B = self.wall_a[sel], self.wall_b[sel]

        # カメラ前方 (zc>eps) の区間だけ残すよう線分をクリップする。
        # 板の上端の方が zc が小さいので、上端で判定すれば四隅とも前方になる。
        eps = 0.08
        base = -C[0] * zh[0] - C[1] * zh[1] + (self.wall_h - C[2]) * zh[2] - eps
        za = A[:, 0] * zh[0] + A[:, 1] * zh[1] + base
        zb = B[:, 0] * zh[0] + B[:, 1] * zh[1] + base
        dz = zb - za
        with np.errstate(divide='ignore', invalid='ignore'):
            t_cross = np.where(np.abs(dz) > 1e-9, -za / dz, np.inf)
        t_lo = np.where((za < 0) & (dz > 0), t_cross, 0.0)
        t_hi = np.where((zb < 0) & (dz < 0), t_cross, 1.0)
        keep = ((za > 0) | (zb > 0)) & (t_hi > t_lo)
        if not np.any(keep):
            return
        A, B = A[keep], B[keep]
        t_lo, t_hi = t_lo[keep][:, None], t_hi[keep][:, None]
        jit = self.wall_jit[sel][keep]
        cols = self.wall_col[sel][keep]
        P0 = A + (B - A) * t_lo
        P1 = A + (B - A) * t_hi

        # 板 1 枚 = 上端 2 点 + 下端 2 点
        n = P0.shape[0]
        z_top = np.full((n, 1), self.wall_h)
        z_bot = np.full((n, 1), self.wall_base)      # 板の下 30 mm は床が見える
        pts = np.concatenate([
            np.hstack([P0, z_top]), np.hstack([P1, z_top]),
            np.hstack([P1, z_bot]), np.hstack([P0, z_bot]),
        ], axis=1).reshape(n * 4, 3)
        uv, zc = self._project(pts)
        uv = uv.reshape(n, 4, 2)
        depth = zc.reshape(n, 4).mean(axis=1)

        # 画面外の板を捨てる
        umin, umax = uv[:, :, 0].min(axis=1), uv[:, :, 0].max(axis=1)
        vmin, vmax = uv[:, :, 1].min(axis=1), uv[:, :, 1].max(axis=1)
        on_screen = (umax > 0) & (umin < self.cam_w) & (vmax > 0) & (vmin < self.cam_h)

        order = np.argsort(-depth)
        for i in order:
            if not on_screen[i]:
                continue
            # 遠いほど暗く (露出とコントラストの手当てを検出器に試させる)
            shade = float(np.clip(1.05 - 0.06 * depth[i], 0.6, 1.0)) * jit[i]
            q = uv[i].astype(np.int32)
            if cols[i] == 0:
                c = (40 * shade, 40 * shade, 176 * shade)      # 赤板
            else:
                c = (236 * shade, 238 * shade, 238 * shade)    # 白板
            cv2.fillConvexPoly(img, q, c)

    # 路面の色 (BGR)。実物の見え方に寄せる。
    _AREA_COLOR = {
        'MU_HIGH': (60, 120, 60),      # 人工芝 (緑)
        'MU_LOW': (222, 224, 228),     # 滑り板 (白っぽい)
        'ROUGH': (237, 192, 76),       # でこぼこ道 (青い風呂マット4枚 p.31)
        'SLOPE': (34, 34, 36),         # 坂道の黒いスポンジシート (p.27)
    }
    _SLOT_COLOR = {'green': (70, 160, 70), 'red': (60, 60, 200),
                   'blue': (200, 90, 60)}

    def _build_ground_cells(self):
        """
        ギミック路面と駐車枠テープを 0.20m のセルに割って、世界座標のまま
        1 つの配列にまとめておく (静的なので起動時に 1 回だけ)。

        セルに割る理由は、大きな面がカメラ近接面をまたぐため (壁と同じ)。
        毎フレーム作り直すと 1 枚 41ms かかっていた (射影呼び出しが
        セルごとに 400 回以上)。ここでまとめておいて、描画側は
        **全セルを 1 回の射影で処理する**。
        """
        cell = 0.20
        areas = [(x0, y0, x1, y1, self._AREA_COLOR[n])
                 for n, x0, y0, x1, y1 in GIMMICK_AREAS
                 if n in self._AREA_COLOR]
        # ⑧駐車枠は「色テープの枠線」であって塗りつぶしではない (幅5cm)。
        # parking_detector はこのテープを見るので、面で塗ると検証にならない。
        tape = 0.05
        for name, col, sx0, sy0, sx1, sy1 in PARKING_SLOTS:
            c = self._SLOT_COLOR.get(col, (200, 200, 200))
            areas += [(sx0, sy0, sx0 + tape, sy1, c),
                      (sx1 - tape, sy0, sx1, sy1, c),
                      (sx0, sy0, sx1, sy0 + tape, c),
                      (sx0, sy1 - tape, sx1, sy1, c)]

        palette, quads, cidx = [], [], []
        for x0, y0, x1, y1, color in areas:
            if color not in palette:
                palette.append(color)
            ci = palette.index(color)
            nx = max(1, int(round((x1 - x0) / cell)))
            ny = max(1, int(round((y1 - y0) / cell)))
            xs = np.linspace(x0, x1, nx + 1)
            ys = np.linspace(y0, y1, ny + 1)
            for i in range(nx):
                for j in range(ny):
                    quads.append([[xs[i], ys[j]], [xs[i + 1], ys[j]],
                                  [xs[i + 1], ys[j + 1]], [xs[i], ys[j + 1]]])
                    cidx.append(ci)
        self.ground_quads = np.array(quads, float)          # (N,4,2)
        self.ground_center = self.ground_quads.mean(axis=1)  # (N,2)
        self.ground_cidx = np.array(cidx, int)
        self.ground_palette = palette

    def _draw_ground_areas(self, img):
        """
        ギミックの路面と駐車枠を地面に描く。

        床が一様グレーだと、lane_detector の床色モデル (直前の床から
        学習する) が④人工芝や②坂道に乗ったときの挙動を
        検証できない。⑧駐車枠の色テープも同じ理由で要る。
        """
        cv2 = self.cv2
        if getattr(self, 'ground_quads', None) is None:
            self._build_ground_cells()

        # 自車が乗っている路面で、地平線より下の下地を塗る。
        # セル分割だけだと、カメラ近接面をまたぐ足元のセルが描けず
        # (四隅のどれかが後方になるため)、一番大きく写る手前がグレーの
        # ままになってしまう。
        here = surface_at(self.x, self.y)
        base = self._AREA_COLOR.get(here)
        if base is not None:
            horizon = int(np.clip(self._horizon_row(), 0, self.cam_h))
            img[horizon:] = base

        # 近いセルだけに絞る → 残り全部を 1 回で射影する
        d2 = np.sum((self.ground_center - np.array([self.x, self.y])) ** 2,
                    axis=1)
        idx = np.where(d2 < (self.render_range + 2.0) ** 2)[0]
        if idx.size == 0:
            return
        q = self.ground_quads[idx]                      # (M,4,2)
        pts = np.concatenate(
            [q.reshape(-1, 2), np.zeros((q.size // 2, 1))], axis=1)
        uv, zc = self._project(pts)
        uv = uv.reshape(-1, 4, 2)
        zc = zc.reshape(-1, 4)

        ok = np.all(zc > 0.08, axis=1)                  # 四隅ともカメラ前方
        umin, umax = uv[:, :, 0].min(axis=1), uv[:, :, 0].max(axis=1)
        vmin, vmax = uv[:, :, 1].min(axis=1), uv[:, :, 1].max(axis=1)
        ok &= (umax >= 0) & (umin <= self.cam_w) & \
              (vmax >= 0) & (vmin <= self.cam_h)
        if not np.any(ok):
            return
        # 遠いセルから描く (画家のアルゴリズム。重なりの前後を正しく)
        order = np.argsort(-d2[idx][ok])
        poly = np.clip(uv[ok][order], -1e4, 1e4).astype(np.int32)
        cols = self.ground_cidx[idx][ok][order]
        for ci, color in enumerate(self.ground_palette):
            sel = poly[cols == ci]
            if sel.size:
                cv2.fillPoly(img, sel, color)

    def _draw_floor_speckle(self, img):
        """
        パンチカーペットの斑点を世界座標に固定して描く。

        床が一様グレーだと lane_detector の位相相関 (対地速度) が効かない。
        模様が世界に固定されていることが重要なので、格子点のハッシュから
        濃淡を決める (フレーム間で同じ点は同じ濃さ)。
        """
        pitch = self.speckle_pitch
        rng_m = min(self.render_range, 2.4)
        i0 = int(math.floor((self.x - rng_m) / pitch))
        i1 = int(math.ceil((self.x + rng_m) / pitch))
        j0 = int(math.floor((self.y - rng_m) / pitch))
        j1 = int(math.ceil((self.y + rng_m) / pitch))
        ii, jj = np.meshgrid(np.arange(i0, i1 + 1), np.arange(j0, j1 + 1))
        ii, jj = ii.ravel(), jj.ravel()
        # 整数ハッシュ → [-1,1) の濃淡
        h = ((ii * 73856093) ^ (jj * 19349663)) & 0xFFFF
        shade = (h / 32768.0) - 1.0

        pts = np.stack([ii * pitch, jj * pitch, np.zeros(ii.size)], axis=1)
        uv, zc = self._project(pts)
        ok = (zc > 0.12)
        u = np.rint(uv[:, 0]).astype(int)
        v = np.rint(uv[:, 1]).astype(int)
        ok &= (u >= 0) & (u < self.cam_w) & (v >= 0) & (v < self.cam_h)
        if not np.any(ok):
            return
        u, v, shade = u[ok], v[ok], shade[ok]
        delta = (shade * 11.0).astype(np.int16)
        base = img[v, u].astype(np.int16)
        img[v, u] = np.clip(base + delta[:, None], 0, 255).astype(np.uint8)

    def _arrow_texture(self):
        """
        矢印LEDボードのテクスチャ。

        実物は 93cm x 19cm の LED 電光掲示板で、96x16 のドットマトリクス
        (parking-signal.pdf に点灯パターンの図がある)。ベタ塗りではなく
        **ドットの粒が見える** ので、そのように描く。粒の間の黒があることで
        検出器から見た彩度・輝度の分布も実物に近くなる。

        図柄 (parking-signal.pdf):
          左 = 青 … 左に斜めの頭 + 右へ伸びる帯
          右 = 紫 … その左右反転
          中 = 緑 … 上向き矢印 (直進)
        """
        cv2 = self.cv2
        cols, rows = 96, 16          # LED の並び
        cell = 4                     # 1 粒あたりの画素
        tw, th = cols * cell, rows * cell
        board = np.full((th, tw, 3), 8, np.uint8)     # 消灯部 (ほぼ黒)

        grid = np.zeros((rows, cols), np.uint8)

        def poly(pts):
            cv2.fillPoly(grid, [np.array([[int(x * cols), int(y * rows)]
                                          for x, y in pts], np.int32)], 1)

        d = self.arrow_dir
        # 色と形はコース・レギュレーション △3 p.30 の写真 (左 = 青 / 右 = 紫 / 中 = 緑)。Unity の ArrowTexture.cs と同じ
        if d == ArrowSign.DIR_LEFT:
            col = (242, 128, 41)                       # BGR: 青
            poly([(0.08, 0.95), (0.23, 0.06), (0.23, 0.95)])
            poly([(0.23, 0.36), (0.93, 0.36), (0.93, 0.95), (0.23, 0.95)])
        elif d == ArrowSign.DIR_RIGHT:
            col = (242, 41, 107)                       # 紫
            poly([(0.92, 0.95), (0.77, 0.06), (0.77, 0.95)])
            poly([(0.07, 0.36), (0.77, 0.36), (0.77, 0.95), (0.07, 0.95)])
        else:
            col = (115, 250, 107)                      # 緑 (直進。予選はこれだけ)
            poly([(0.50, 0.03), (0.07, 0.70), (0.93, 0.70)])
            poly([(0.30, 0.70), (0.70, 0.70), (0.70, 0.97), (0.30, 0.97)])

        # 点灯セルを「粒」として描く (周囲 1px を黒く残す)
        ys, xs = np.nonzero(grid)
        for gy, gx in zip(ys, xs):
            y0, x0 = gy * cell, gx * cell
            board[y0:y0 + cell - 1, x0:x0 + cell - 1] = col
        return board

    def _draw_posts(self, img, bx):
        """
        矢印標識を支える SUS フレーム (支柱と上桟)。

        これが無いと掲示板が宙に浮いて見える。実物は高さ 65cm・幅 155cm の門型フレームで、
        **支柱は狭い道の左右の紅白の板のすぐ外側に立つ** (レギュレーション p.30)。門の上端から 30cm は
        門の幅いっぱいの黒い板で、その中央に LED (93x19cm) が付く。
        走路の中には柱は無く、車は掲示板の下をくぐる。
        """
        cv2 = self.cv2
        post_h = ARROW_SIGN['post_h']
        r = ARROW_SIGN['post_r']        # SUS パイプの見かけの太さ (片側)
        py0, py1 = ARROW_SIGN['post_y']
        for py in (py0, py1):
            quad = np.array([[bx, py - r, post_h], [bx, py + r, post_h],
                             [bx, py + r, 0.0], [bx, py - r, 0.0]])
            uv, zc = self._project(quad)
            if np.any(zc <= 0.08):
                continue
            cv2.fillConvexPoly(img, uv.astype(np.int32), (150, 152, 155))
        # 上桟 (左右の支柱をつなぐ)
        top = np.array([[bx, py0, post_h], [bx, py1, post_h],
                        [bx, py1, post_h - 2 * r], [bx, py0, post_h - 2 * r]])
        uv, zc = self._project(top)
        if not np.any(zc <= 0.08):
            cv2.fillConvexPoly(img, uv.astype(np.int32), (150, 152, 155))
        # 黒い板 (検出器は、標識のまわりが黒いことも条件にしている)
        back = np.array([[bx, py0 + r, post_h], [bx, py1 - r, post_h],
                         [bx, py1 - r, post_h - 0.30], [bx, py0 + r, post_h - 0.30]])
        uv, zc = self._project(back)
        if not np.any(zc <= 0.08):
            cv2.fillConvexPoly(img, uv.astype(np.int32), (26, 24, 24))

    def _draw_arrow_board(self, img):
        """矢印標識を世界に置いて画像へ透視貼り付け。"""
        cv2 = self.cv2
        bx, by, bz = self.arrow_gate_xyz
        hw, hh = ARROW_SIGN['board_w'] / 2.0, ARROW_SIGN['board_h'] / 2.0
        self._draw_posts(img, bx)
        # 車の左(-y側)がテクスチャ左になるよう TL,TR,BR,BL を並べる
        corners = np.array([
            [bx, by - hw, bz + hh],   # top-left  (車から見て左上)
            [bx, by + hw, bz + hh],   # top-right
            [bx, by + hw, bz - hh],   # bottom-right
            [bx, by - hw, bz - hh],   # bottom-left
        ])
        uv, zc = self._project(corners)
        if np.any(zc <= 0.05):
            return
        dst = uv.astype(np.float32)
        # 画面から大きく外れていれば描かない
        if dst[:, 0].max() < 0 or dst[:, 0].min() > self.cam_w or \
           dst[:, 1].max() < 0 or dst[:, 1].min() > self.cam_h:
            return
        # 裏側は黒いプラダン (レギュレーション p.30 の背面図)。表を貼ったままだと
        # 通過後に後ろから矢印が見えてしまい、検出器が誤った向きを掴む。
        # 掲示板は狭い道の入口を向いている (+x 側から読む)。
        if self.x < bx:
            tex = np.full((16, 96, 3), 26, np.uint8)
        else:
            tex = self._arrow_texture()
        th, tw = tex.shape[:2]
        src = np.array([[0, 0], [tw - 1, 0], [tw - 1, th - 1], [0, th - 1]], np.float32)
        Hm = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(tex, Hm, (self.cam_w, self.cam_h))
        mask = cv2.warpPerspective(np.full((th, tw), 255, np.uint8), Hm,
                                   (self.cam_w, self.cam_h))
        img[mask > 0] = warped[mask > 0]

    def _draw_opponents(self, img):
        """他車を暗い箱として描画 (追い抜き検証の土台)。"""
        opp = getattr(self, '_opp_rel', None)
        if opp is None or not opp['ahead']:
            return
        cv2 = self.cv2
        # 他車の世界座標を自車相対から復元
        lx, ly = opp['lx'], opp['ly']
        wx = self.x + lx * math.cos(self.yaw) - ly * math.sin(self.yaw)
        wy = self.y + lx * math.sin(self.yaw) + ly * math.cos(self.yaw)
        w2, hgt = 0.10, 0.14
        corners = np.array([
            [wx, wy - w2, hgt], [wx, wy + w2, hgt],
            [wx, wy + w2, 0.0], [wx, wy - w2, 0.0]])
        uv, zc = self._project(corners)
        if np.any(zc <= 0.05):
            return
        pts = uv.astype(np.int32)
        cv2.fillConvexPoly(img, pts, (40, 40, 45))

    def _scene_light(self):
        """
        区間ごとの見え方 (ゲインと色かぶり)。/camera/brightness と辻褄を合わせる。

        ①トンネル: 漆黒シートで暗く色も飛ぶ → lane_detector は valid=false を
        返し、BT が ToF の壁沿い走行へ切り替わるはず、という筋書きを検証できる。
        ③ライトかく乱: ステージライトで明滅＋色かぶり。
        """
        gim = getattr(self, '_gimmick', None)
        if gim == 'TUNNEL':
            return 0.16, (1.0, 1.0, 1.0), 0.75
        if gim == 'LIGHT_DISTURB':
            gain = 1.0 + 0.46 * math.sin(self.sim_time * 6.0)
            # 7 パターンの照明色を順に当てる (大会仕様)
            tints = [(1.0, 1.0, 1.0), (1.35, 0.85, 0.85), (0.85, 1.3, 0.85),
                     (0.85, 0.85, 1.35), (1.25, 1.2, 0.8), (0.8, 1.2, 1.25),
                     (1.3, 0.85, 1.25)]
            return gain, tints[int(self.sim_time / 2.0) % 7], 0.0
        return 1.0, (1.0, 1.0, 1.0), 0.0

    def publish_camera(self):
        cv2 = self.cv2
        # 誰も見ていないなら描かない (検出器を止めた実行を軽くするため)
        if self.pub_cam.get_subscription_count() == 0:
            return
        W, H = self.cam_w, self.cam_h
        img = np.empty((H, W, 3), np.uint8)
        horizon = int(np.clip(self._horizon_row(), 0, H))
        img[:horizon] = (110, 110, 110)      # 会場(中庸グレー)
        img[horizon:] = (95, 95, 92)         # パンチカーペット(濃いグレー)
        # ギミック路面と駐車枠 → その上に斑点 (カーペットの模様)
        self._draw_ground_areas(img)
        if self.floor_speckle:
            self._draw_floor_speckle(img)
        if self.draw_walls:
            self._draw_walls(img)
        self._draw_opponents(img)
        self._draw_arrow_board(img)

        # --- 区間ごとの照明 (①トンネルの暗転 / ③ライトかく乱) ---
        gain, tint, desat = self._scene_light()
        if gain != 1.0 or tint != (1.0, 1.0, 1.0) or desat > 0.0:
            f = img.astype(np.float32)
            if desat > 0.0:
                gray = f.mean(axis=2, keepdims=True)
                f = (1.0 - desat) * f + desat * gray
            f *= gain * np.array(tint, np.float32)
            img = np.clip(f, 0, 255).astype(np.uint8)

        # 軽いノイズ (検出器のロバスト性を試す)
        if self.noise > 0:
            n = self._noise_bank[self._noise_i]
            self._noise_i = (self._noise_i + 1) % len(self._noise_bank)
            img = cv2.add(img, n, dtype=cv2.CV_8U)

        # 実機の camera_node は見物人よけに上端を捨ててから配信する。
        # perception.yaml の roi_top/roi_bottom はクロップ後の高さ基準なので、
        # sim でも同じ割合を捨てないと矢印の ROI が sim と実機でずれる。
        if self._cam_crop_top_px:
            img = img[self._cam_crop_top_px:]

        # 輝度は合成画像の実測値を流す (zone_estimator のトンネル判定と整合させる)
        self._cam_brightness = float(img.mean())
        msg = self.cam_bridge.cv2_to_imgmsg(img, 'bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.pub_cam.publish(msg)

    # =================================================================
    # Unity 描画 (camera_backend:=unity)
    # =================================================================
    RENDER_STATE_FIELDS = (
        'stamp_sec', 'stamp_nanosec', 'x', 'y', 'yaw', 'sim_time',
        'arrow_dir', 'narrow_divider', 'pitch',
        'opp_valid', 'opp_x', 'opp_y', 'opp_yaw',
        'v', 'steer', 'a_lat',          # 車体の見た目 (タイヤ回転・前輪の切れ角・ロール)
        'distance')                     # 走行距離 (レース表示の順位用)

    def _publish_render_state(self, stamp):
        opp = getattr(self, '_opp_world', None) if self.spawn_opp else None
        m = Float64MultiArray()
        m.data = [float(stamp.sec), float(stamp.nanosec),
                  float(self.x), float(self.y), float(self.yaw),
                  float(self.sim_time), float(self.arrow_dir),
                  1.0 if self.course.narrow_divider else 0.0,
                  float(getattr(self, '_pitch', 0.0)),
                  1.0 if opp is not None else 0.0,
                  *(opp if opp is not None else (0.0, 0.0, 0.0)),
                  float(self.v), float(self.steer),
                  float(getattr(self, '_a_lat', 0.0)),
                  float(self.distance)]
        self.pub_render.publish(m)

    def cb_unity_image(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8') or not msg.data:
            return
        # 平均輝度だけ欲しいので 4 画素おきに間引く (320x216 で 1/16)
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self._cam_brightness = float(img[::4, ::4].mean())

    # =================================================================
    def _tilt_lidar(self, ranges):
        """走査面の傾き (パラメータ lidar_pitch_deg ほか)。2D の壁の距離を、光線ごとの高さで床・すき間・越えに直す。"""
        p0, roll, k_dec, vib = self.lidar_tilt
        pitch = p0 + k_dec * max(0.0, -float(getattr(self, '_a_long', 0.0)))
        if vib > 0.0 and abs(self.v) > 0.2:
            pitch += float(self.rng.normal(0.0, vib))
        th = self.lidar_angles
        slope = np.tan(pitch * np.cos(th) - roll * np.sin(th))      # 距離 1 m あたりビームが下がる量
        h = self.lidar_h
        z = h - ranges * slope                                      # 壁に当たる所の高さ
        with np.errstate(divide='ignore', invalid='ignore'):
            d_floor = np.where(slope > 1e-6, h / slope, np.inf)
        wall_ok = (ranges < self.lidar_max) & (z >= self.wall_base) & (z <= self.wall_h)
        floor_hit = (d_floor < np.where(wall_ok, ranges, np.inf)) & (d_floor < self.lidar_max) \
            & (self.rng.random(ranges.shape) < self.lidar_floor_p)
        out = np.where(wall_ok, ranges, self.lidar_max)
        return np.where(floor_hit, d_floor, out)

    def publish_lidar(self):
        """
        A1M8 相当の 2D スキャンを配信し、そこから角度セクタ最小で
        仮想 ToF (左右/斜め/前方) を切り出して既存トピックへ流す。

        セクタ最小 = その方向±窓内の最近点。単一ペンシルビームの真横 ToF と違い、
        ヘアピン頂点でも内壁・外壁の両方を確実に捉えられるので、wall_follow の
        両側センタリングが効き、外壁への吸い込みが起きにくい。
        """
        stamp = self.get_clock().now().to_msg()
        # 射出点は車体中心ではなく LiDAR の取付位置 (前方マウント)。
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        sx = self.x + self.lidar_mx * c - self.lidar_my * s
        sy = self.y + self.lidar_mx * s + self.lidar_my * c
        pre = getattr(self, '_lidar_ranges_pre', None)     # 派生 (vehicle_sim_race) が同じ線分で計算済みなら使う
        ranges = pre if pre is not None else raycast_multi(self.segs, sx, sy,
                                                           self.yaw + self.lidar_myaw + self.lidar_angles, self.lidar_max)
        if self.lidar_rolling and len(self._pose_hist) > 1:
            T = 1.0 / self.lidar_rate
            t0 = self.get_clock().now().nanoseconds * 1e-9 - T
            stamp.sec, stamp.nanosec = int(t0), int((t0 % 1.0) * 1e9)
            h = np.array(self._pose_hist)
            tb = t0 + T * (math.pi - self.lidar_angles) / (2.0 * math.pi)
            xb, yb, wb = (np.interp(tb, h[:, 0], q) for q in (h[:, 1], h[:, 2], np.unwrap(h[:, 3])))
            cb, sb = np.cos(wb), np.sin(wb)
            ranges = raycast_multi(self.segs, (xb + self.lidar_mx * cb - self.lidar_my * sb)[:, None],
                                   (yb + self.lidar_mx * sb + self.lidar_my * cb)[:, None],
                                   wb + self.lidar_myaw + self.lidar_angles, self.lidar_max)
        if any(self.lidar_tilt):
            ranges = self._tilt_lidar(ranges)
        elif not self._sees_wall['lidar']:          # スキャン面が板の帯の外
            ranges = np.full_like(ranges, self.lidar_max)
        ranges_tof = ranges
        if self.black_area is not None:
            # 黒シートの壁に当たった光線は返らない (他車に当たった光線は返す。壁だけの距離はレース版が渡す)
            walls = getattr(self, '_lidar_walls_pre', None)
            walls = ranges if walls is None else walls
            ang = self.yaw + self.lidar_myaw + self.lidar_angles
            hx, hy = sx + ranges * np.cos(ang), sy + ranges * np.sin(ang)
            x0, y0, x1, y1 = self.black_area
            black = ((ranges < self.lidar_max) & (ranges >= walls - 1e-4)
                     & (hx >= x0 - 0.05) & (hx <= x1 + 0.05) & (hy >= y0 - 0.05) & (hy <= y1 + 0.05)   # 縁の壁も含める
                     & (self.rng.random(ranges.shape) < self.black_p))
            ranges_tof = ranges
            ranges = np.where(black, self.lidar_max, ranges)
            if self.tof_black:
                ranges_tof = ranges
        # 仮想他車の車体 (M-05 0.40 × 0.19 m の四角形) も LiDAR に写す。
        # 以前は前方超音波にしか反映しておらず、LiDAR だけの障害物検出を試せなかった
        opp_w = getattr(self, '_opp_world', None) if self.spawn_opp else None
        if opp_w is not None:
            ox, oy, oyaw = opp_w
            co, so = math.cos(oyaw), math.sin(oyaw)
            corners = [(ox + a * co - b * so, oy + a * so + b * co)
                       for a, b in ((0.20, 0.095), (0.20, -0.095),
                                    (-0.20, -0.095), (-0.20, 0.095))]
            box = [(*corners[k], *corners[(k + 1) % 4]) for k in range(4)]
            r_opp = raycast_multi(np.asarray(box), sx, sy, self.yaw + self.lidar_myaw + self.lidar_angles,
                                  self.lidar_max)
            ranges = np.minimum(ranges, r_opp)
            ranges_tof = np.minimum(ranges_tof, r_opp)

        # --- /scan (可視化・将来のフルスキャン利用向け) ---
        noisy = ranges + self.rng.normal(0.0, self.noise, size=ranges.shape)
        if self.lidar_noise_ratio > 0.0:
            noisy = noisy + ranges * self.rng.normal(0.0, self.lidar_noise_ratio, size=ranges.shape)
        out = np.where(ranges >= self.lidar_max, float('inf'),
                       np.maximum(self.lidar_min, noisy))
        msg = LaserScan()
        msg.header.stamp = stamp
        # 実機の rplidar_node は frame_id='laser' で出し、lidar.launch.py が
        # base_link → laser の静的 TF を配る。sim は TF を増やさずに済むよう
        # base_link のまま出す (レイの起点には lidar_mount_* を既に適用済み
        # なので、sensor_fusion 側の扱いは実機と同じになる)。
        msg.header.frame_id = 'base_link'
        msg.angle_min = float(-self.lidar_fov / 2.0)
        msg.angle_max = float(self.lidar_fov / 2.0)
        msg.angle_increment = float(self.lidar_res)
        msg.time_increment = 0.0
        msg.scan_time = float(1.0 / self.lidar_rate)
        msg.range_min = float(self.lidar_min)
        msg.range_max = float(self.lidar_max)
        msg.ranges = [float(v) for v in out]
        if self.lidar_latency > 0.0:
            self._scan_q.append((time.monotonic() + self.lidar_latency, msg))
        else:
            self.pub_scan.publish(msg)

        # --- 角度セクタ最小で仮想 ToF を切り出す ---
        half = self.lidar_sector / 2.0

        def sector_min(center):
            m = (self.lidar_angles >= center - half) & \
                (self.lidar_angles <= center + half)
            return float(np.min(ranges_tof[m])) if np.any(m) else float('inf')

        d_l = sector_min(math.pi / 2.0)
        d_r = sector_min(-math.pi / 2.0)
        d_fl = sector_min(math.pi / 4.0)
        d_fr = sector_min(-math.pi / 4.0)
        d_f = sector_min(0.0)

        # 前方の他車 (LiDAR は壁しか見ないので明示的に反映)
        opp = getattr(self, '_opp_rel', None)
        if opp is not None and opp['ahead'] and abs(opp['ly']) < 0.18:
            d_f = min(d_f, math.hypot(opp['lx'], opp['ly']))

        self._pub_range(self.pub_tof_l, stamp, 'tof_left', d_l, self.lidar_max)
        self._pub_range(self.pub_tof_r, stamp, 'tof_right', d_r, self.lidar_max)
        self._pub_range(self.pub_tof_fl, stamp, 'tof_fl', d_fl, self.lidar_max)
        self._pub_range(self.pub_tof_fr, stamp, 'tof_fr', d_fr, self.lidar_max)
        self._pub_range(self.pub_sonar, stamp, 'sonar_front', d_f,
                        self.lidar_max, Range.ULTRASOUND)

    # =================================================================
    def _publish_mag(self, stamp):
        """
        地磁気 (AK8963 相当) を車体座標で配信する。

        水平磁場を車体座標へ回し、ハードアイアン(固定オフセット)と
        ノイズを載せる。会場の鉄骨/SUS支柱を模した擾乱ゾーンでは
        方位がでたらめになるので、pose_fusion 側で弾けるかを試せる。
        """
        # 磁北方向 (odom 座標) に対する車体ヨー
        head = self.yaw - self.mag_decl
        bx = self.mag_field * math.cos(-head)
        by = self.mag_field * math.sin(-head)

        zx, zy, zr, zamp = self.mag_zone
        if zr > 0.0 and math.hypot(self.x - zx, self.y - zy) < zr:
            # 擾乱: 位置で決まる固定方向の大きな付加磁場
            ang = 2.7 * self.x + 1.9 * self.y
            bx += zamp * math.cos(ang)
            by += zamp * math.sin(ang)

        bx += self.mag_hard_iron[0] + float(self.rng.normal(0, self.mag_noise))
        by += self.mag_hard_iron[1] + float(self.rng.normal(0, self.mag_noise))

        m = MagneticField()
        m.header.stamp = stamp
        m.header.frame_id = 'imu_link'
        # ROS の MagneticField は [T]。uT から変換する。
        m.magnetic_field.x = bx * 1e-6
        m.magnetic_field.y = by * 1e-6
        m.magnetic_field.z = -20.0e-6      # 伏角ぶんの鉛直成分 (方位には使わない)
        self.pub_mag.publish(m)

    # =================================================================
    def publish_perception(self):
        """
        コースの真値から LaneInfo を生成する。
        lane_detector の代替なので、画像処理そのものは検証されない点に注意。
        """
        stamp = self.get_clock().now().to_msg()
        gim = getattr(self, '_gimmick', None)

        # 本物の lane_detector に /lane_info を明け渡している場合は出さない
        if not self.publish_lane:
            self._publish_arrow(stamp, gim)
            return

        lane = LaneInfo()
        lane.header.stamp = stamp
        lane.header.frame_id = 'base_link'

        # トンネル内はカメラが使えない設定にして、BT の ToF 切替を検証する
        if gim == 'TUNNEL':
            lane.valid = False
            lane.source = LaneInfo.SOURCE_RANGE
            lane.confidence = 0.0
            self.pub_lane.publish(lane)
            self._publish_arrow(stamp, gim)
            return

        s, d, psi = self.course.nearest(self.x, self.y)
        heading_err = math.atan2(math.sin(psi - self.yaw),
                                 math.cos(psi - self.yaw))

        lane.valid = True
        lane.source = LaneInfo.SOURCE_COLOR
        lane.confidence = 0.55 if gim == 'LIGHT_DISTURB' else 0.85
        lane.lookahead_m = 0.55
        lane.cross_track_error_m = float(-d)
        lane.heading_error_rad = float(heading_err)
        # 前方の見通し距離を実際の前方クリアランスで与える (カメラ相当)。
        # 直線では大きく (=速く走れる)、カーブ/ヘアピン手前では自然に短くなり
        # lane_follow の v_sight が手前で減速する (①早めの減速を暗黙に実現)。
        lane.free_distance_m = float(raycast(self.segs, self.x, self.y,
                                             self.yaw, 3.0))
        # コリドー幅と左右余裕は **実際の壁からレイキャストで** 出す。
        # ギミック名で 0.35m を返すやり方だと、予選ラウンドのように
        # ⑤狭い道の中央仕切りを外した条件で「狭くないのに狭い」と誤って
        # 伝わり、下流 (zone_estimator の NARROW 判定) が実際の測距と
        # 食い違ってしまう。
        m_l = float(raycast(self.segs, self.x, self.y,
                            self.yaw + math.pi / 2.0, 2.0))
        m_r = float(raycast(self.segs, self.x, self.y,
                            self.yaw - math.pi / 2.0, 2.0))
        lane.corridor_width_m = float(min(m_l + m_r, 2.0))
        lane.left_margin_m = m_l
        lane.right_margin_m = m_r

        # 前方の中心線サンプル
        pts = []
        for k in range(1, 8):
            ds = 0.12 * k
            idx = np.searchsorted(self.course.cum_len,
                                  (s + ds) % self.course.total_length)
            idx = min(idx, len(self.course.center) - 1)
            px, py = self.course.center[idx]
            dx, dy = px - self.x, py - self.y
            lx = dx * math.cos(-self.yaw) - dy * math.sin(-self.yaw)
            ly = dx * math.sin(-self.yaw) + dy * math.cos(-self.yaw)
            pts.append(Point(x=float(lx), y=float(ly), z=0.0))
        lane.centerline = pts

        if len(pts) >= 5:
            xs = np.array([p.x for p in pts])
            ys = np.array([p.y for p in pts])
            if xs.max() - xs.min() > 0.05:
                a, b, _ = np.polyfit(xs, ys, 2)
                lane.curvature_1pm = float(2 * a / (1 + b * b) ** 1.5)

        self.pub_lane.publish(lane)
        self._publish_arrow(stamp, gim)

    def _cb_arrow_master(self, m):
        if m.data in (1, 2, 3) and m.data != self.arrow_dir:
            self.arrow_dir = int(m.data)
            self.get_logger().info(f"矢印信号を更新 (先頭の sim に合わせる): {_ARROW_DIR_NAMES[self.arrow_dir]}")

    def _publish_arrow_dir(self):
        self.pub_arrow_dir.publish(Int32(data=int(self.arrow_dir)))

    def _arrow_from_sim(self, stamp):
        """看板の手前 5 m 以内で看板の方 (±60°) を向いている間だけ、sim の矢印を出す。"""
        s = ARROW_SIGN
        dx, dy = s['x'] - self.x, 0.5 * (s['post_y'][0] + s['post_y'][1]) - self.y
        ang = math.atan2(dy, dx) - self.yaw
        ang = math.atan2(math.sin(ang), math.cos(ang))
        seen = math.hypot(dx, dy) < 5.0 and abs(ang) < math.radians(60.0)
        a = ArrowSign()
        a.header.stamp = stamp
        a.detected = bool(seen)
        a.direction = self.arrow_dir if seen else ArrowSign.DIR_UNKNOWN
        a.stable_direction = a.direction
        a.stable_count = 10 if seen else 0
        a.confidence = 0.9 if seen else 0.0
        a.distance_m = float(math.hypot(dx, dy))
        self.pub_arrow.publish(a)

    def _publish_arrow(self, stamp, gim):
        if self.arrow_from_sim and not self.use_camera:
            self._arrow_from_sim(stamp)
            return
        if not self.truth_topics:
            return                          # 真値の矢印は実機に無い (実機はカメラの arrow_detector)
        # use_camera のときは本物の arrow_detector が /arrow_sign を出すので
        # 偽の矢印は publish しない (トピック衝突を避ける)。
        if self.use_camera:
            return
        a = ArrowSign()
        a.header.stamp = stamp
        if gim == 'ARROW_GATE':
            a.detected = True
            a.direction = self.arrow_dir
            a.stable_direction = self.arrow_dir
            a.stable_count = 10
            a.confidence = 0.9
            a.distance_m = 2.0
        else:
            a.detected = False
            a.direction = ArrowSign.DIR_UNKNOWN
            a.stable_direction = ArrowSign.DIR_UNKNOWN
        self.pub_arrow.publish(a)

    # =================================================================
    def _pub_range(self, pub, stamp, frame, value, max_r,
                   rtype=Range.INFRARED):
        if frame.startswith(self._range_off):
            return
        if self._flaky and frame.startswith(self._flaky):
            u = float(self.rng.random())
            if u < self._drop_p:
                return
            if u < self._drop_p + self._ghost_p:
                value = float(self.rng.uniform(0.03, 0.40))
        m = Range()
        m.header.stamp = stamp
        m.header.frame_id = frame
        m.radiation_type = rtype
        m.field_of_view = 0.3
        m.min_range = 0.02
        m.max_range = max_r
        noisy = value + float(self.rng.normal(0.0, self.noise))
        m.range = float('inf') if value >= max_r else float(max(0.02, noisy))
        pub.publish(m)

    def _pub_f(self, pub, value):
        m = Float32()
        m.data = float(value)
        pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
