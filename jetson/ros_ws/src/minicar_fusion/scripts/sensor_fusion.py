#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
センサフュージョン層。全センサを 1 箇所で束ね、下流が「何を信じるか」を
毎回考えなくて済むようにする。

入力:
  RPM (車輪距離)   /sensors/wheel_distance      速度と走行距離
  IMU (ジャイロ)   /imu/yaw_rate                ヨー角の予測
  地磁気           /imu/mag                     ヨー角の絶対補正 (擾乱時は棄却)
  ToF x4           /sensors/tof_{left,right,fl,fr}   (すべて前方側)
  超音波           /sensors/sonar_front, /sensors/sonar_rear
  LiDAR            /scan                        (無制限クラス)
  RGB カメラ       /lane_info, /opponent_info, /perception/ground_speed
  路面推定         /surface_state               スリップ率の補助

出力:
  /fusion/odom       nav_msgs/Odometry          融合した自己位置・姿勢・速度
  /fusion/state      minicar_msgs/FusionState   統合状態＋各センサの健全性
  /fusion/local_map  nav_msgs/OccupancyGrid     車体固定のローカル占有格子

設計の要点:
  - ヨーは EKF (ヨー角 + ジャイロバイアス) で、地磁気は「大きさ」と
    「残差」でゲートしてから使う。会場の鉄骨・SUS 支柱で暴れるため。
  - 格子は毎周期作り直す。車体固定なので自己位置の誤差が蓄積しない。
  - センサが落ちても格子は残りのセンサだけで成立する。何が寄与したかは
    FusionState.ok_* と range_sources で下流に伝える。
  - 鮮度判定は「受信時刻」ではなく **メッセージのタイムスタンプ** で行う。
    到着が遅れた古いデータをそのまま格子や EKF に入れると、実際には
    もう通り過ぎた壁を障害物として見続けることになる。受信時点で
    max_age を超えているものは捨て、採用したデータの stamp を基準に
    ok_* を決める (下流はこれを見て信じる/信じないを判断する)。
    ヘッダを持たない Float32 系 (ジャイロ/車輪速/対地速度) だけは
    到着時刻で代用する (実機ドライバ側でスタンプ付きに揃えるのが本筋)。
"""

import collections
import math
import os
import sys
import threading

import numpy as np

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from std_msgs.msg import Float32, Float64, Bool, Float32MultiArray
from sensor_msgs.msg import Range, LaserScan, MagneticField, Imu
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Quaternion, TransformStamped

from minicar_msgs.msg import LaneInfo, OpponentInfo, SurfaceState, FusionState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fusion_ekf import YawEkf, HardIron, mag_heading, blend_speed, wrap_pi
from local_grid import LocalGrid
from oncoming import OncomingDetector
from scan_match import DistanceField, ScanMatcher, scan_to_points
from pose_confidence import PoseConfidence, view_mismatch


def sim_scripts_dir():
    """コース定義 (minicar_sim の course.py) がある場所を返す。無ければ None。

    ここを絶対パス直書きにすると、ワークスペースを別の場所に clone した
    瞬間に読み込みが失敗する。しかも失敗は下の except で握られてスキャン
    マッチと進入回避が **黙って無効になる** ため、走行中は「なぜか自己位置
    が流れる」としか見えない。install ツリーを ament index で引き、
    駄目ならソースツリーを自分の位置から相対で辿る。
    """
    cands = []
    try:
        from ament_index_python.packages import get_package_prefix
        cands.append(os.path.join(
            get_package_prefix('minicar_sim'), 'lib', 'minicar_sim'))
    except Exception:       # noqa: BLE001  minicar_sim 未ビルドなら次を見る
        pass
    # symlink-install だと __file__ は install 側なので realpath で src へ戻す。
    here = os.path.dirname(os.path.realpath(__file__))
    cands.append(os.path.normpath(
        os.path.join(here, '..', '..', 'minicar_sim', 'scripts')))
    for c in cands:
        if os.path.isfile(os.path.join(c, 'course.py')):
            return c
    return None


def _stride(step_rad, increment):
    """角度の間引き幅 [rad] → LaserScan の添字の間引き (0 以下は間引かない)。"""
    if step_rad <= 0.0 or increment <= 0.0:
        return 1
    return max(1, int(round(step_rad / increment)))


def front_still(r_prev, r_now, angle_min, angle_inc, half_fov=0.175, max_range=3.0, half_width=0.15):
    """正面 ±25 度の測距が 2 枚のスキャンでどれだけ変わったか (中央値 [m]) と点数。

    stall_evidence は「車輪の言うとおり進んだ」仮説を景色に当てはめて比べるので、車輪の言う距離が
    見えている景色の奥行きより大きいと点が足りず「判断できない」に倒れる (2026-10-12 実機: 芝の上で
    止まったまま見積もりの車輪速 1〜2 m/s が 6 秒続き、判定は 5 秒遅れ、立った 1 秒後に「解消」へ戻った)。
    前へ進めば正面の測距は進んだぶん縮むので、正面だけを見れば仮説の当てはめは要らない。
    見るのは正面 ±10 度・3 m 以内だけ。広く遠くまで取ると、通路をまっすぐ走るとき横の壁 (同じ方位の測距は
    進んでも変わらない) が大半を占めて「動いていない」に見える (2026-10-12 実機: ±25 度・20 m で L2 の直線を
    走行中に誤って立ち、位置を 0.5 秒止めて 0.93 m の飛びと 3 秒の遅れになった)。正面 3 m 以内に物が無ければ判断しない。
    さらに車の正面の帯 (左右 half_width) に入る点だけにする。±10 度の扇のままだと、壁から 0.26 m の所を壁と平行に
    走るとき 1.5 m 先から横の壁が扇に入り、向きが振れなければ測距が変わらず「止まっている」と出る (2026-10-13 sim:
    北の直線を 2.7 m/s で走行中に立ち、位置を止めて 1.26 m の飛び → 西の壁に衝突)。
    """
    r_prev = np.asarray(r_prev, dtype=float)
    r_now = np.asarray(r_now, dtype=float)
    if r_prev.shape != r_now.shape:
        return float('nan'), 0
    a = angle_min + np.arange(r_prev.size) * angle_inc
    m = ((np.abs(a) < half_fov) & np.isfinite(r_prev) & np.isfinite(r_now)
         & (r_prev > 0.05) & (r_now > 0.05) & (r_prev < max_range) & (r_now < max_range)
         & (np.abs(r_prev * np.sin(a)) < half_width))
    n = int(m.sum())
    if n < 10:
        return float('nan'), n
    return float(np.median(np.abs(r_now[m] - r_prev[m]))), n


def yaw_to_quat(yaw):
    return Quaternion(w=math.cos(yaw * 0.5), x=0.0, y=0.0, z=math.sin(yaw * 0.5))


def stall_evidence(r_prev, r_now, angle_min, angle_inc, moved_m, max_range=3.0, half_fov=1.22):
    """2 枚のスキャンが「動いていない」「車輪の言うとおり moved_m 進んだ」のどちらに合うかを比べる。

    戻り値 (res_still, res_moved, n): それぞれの仮説での測距の食い違い (中央値 [m]) と使えた点数。
    壁に沿ってまっすぐ進むときは、どちらの仮説でも食い違いが小さい (= 判断できない) のが正しい。
    実機の RPM センサは、モータが止められたまま通電されていると誤パルスを出す
    (2026-10-10: 人工芝で前輪が止まっているのに 0.16 m/s 相当を数え続けた)。
    """
    r_prev = np.asarray(r_prev, dtype=float)
    r_now = np.asarray(r_now, dtype=float)
    if r_prev.shape != r_now.shape:
        return 0.0, 0.0, 0
    a = angle_min + np.arange(r_prev.size) * angle_inc
    m = np.isfinite(r_prev) & (r_prev > 0.05) & (r_prev < max_range) & (np.abs(a) < half_fov)
    if m.sum() < 40:
        return 0.0, 0.0, int(m.sum())
    # 前の点を「moved_m 進んだ車」から見た位置へ移し、いまのスキャンの同じ方位の測距と比べる
    x = r_prev[m] * np.cos(a[m]) - moved_m
    y = r_prev[m] * np.sin(a[m])
    idx = np.rint((np.arctan2(y, x) - angle_min) / angle_inc).astype(int)
    ok = (idx >= 0) & (idx < r_now.size) & (x > 0.05)
    idx, r2 = idx[ok], np.hypot(x, y)[ok]
    ok2 = np.isfinite(r_now[idx]) & (r_now[idx] > 0.05)
    same = m & np.isfinite(r_now) & (r_now > 0.05)
    if ok2.sum() < 40 or same.sum() < 40:
        return 0.0, 0.0, int(min(ok2.sum(), same.sum()))
    res_moved = float(np.median(np.abs(r_now[idx][ok2] - r2[ok2])))
    res_still = float(np.median(np.abs(r_now[same] - r_prev[same])))
    return res_still, res_moved, int(min(ok2.sum(), same.sum()))



def wrap_pi_arr(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi

class SensorFusion(Node):

    def __init__(self):
        super().__init__('sensor_fusion')

        d = self.declare_parameter
        d('rate_hz', 20.0)
        d('data_timeout_s', 0.5)
        # 鮮度の猶予 [s]。センサ 1 周期ぶんの古さは正常なので、これを超えたぶんだけ
        # data_health を下げる。0 で従来どおり (正常時でも 30 ms 級の古さで 0.93 になり、
        # 下流が全区間で 7 % 減速していた。sim 2026-09-26)。
        d('health_age_grace_s', 0.0)
        # タイムスタンプ基準の受け入れ上限。これより古いメッセージは捨てる。
        d('max_age_s', 0.25)            # 測距・画像に共通の既定
        d('max_age_scan_s', 0.15)       # LiDAR は速いので厳しめ
        d('max_age_camera_s', 0.40)     # カメラは処理が重いぶん緩め

        # --- 姿勢 ---
        d('use_magnetometer', True)
        d('mag_nominal_ut', 46.0)          # 水平磁場の期待値
        d('mag_magnitude_tol', 0.45)       # 期待値からのずれ許容 (割合)
        d('mag_max_innovation_deg', 35.0)  # これを超える残差は擾乱として棄却
        d('mag_declination_deg', 0.0)
        d('auto_hard_iron', True)
        d('gyro_process_noise', 0.004)
        d('bias_process_noise', 2.0e-6)
        d('mag_sigma_deg', 17.0)
        d('publish_tf', False)             # odom→base_link を LiDAR で直した位置で出す。true なら odometry_node の publish_tf は false にする

        # --- 格子 ---
        d('grid_x_min', -0.30)
        d('grid_x_max', 2.50)
        d('grid_y_min', -1.20)
        d('grid_y_max', 1.20)
        d('grid_res', 0.05)
        d('tof_hit_radius_m', 0.04)
        d('sonar_hit_radius_m', 0.10)      # 超音波はビームが広い
        d('lidar_hit_radius_m', 0.03)
        # 間引きは点数ではなく角度で指定する (実機 UST-20LX-H01 は 0.125度、
        # sim は 0.5度 と解像度が違っても同じ意味になるように)。
        # 空きのレイ掃引は重いので粗く、当たった点は安いので全点 (0 = 間引かない)。
        d('lidar_free_step_deg', 1.5)
        d('lidar_hit_step_deg', 0.0)
        d('scan_match_step_deg', 1.0)      # 照合は点数 x 343 姿勢で効くので粗め
        # LiDAR の取付位置 (base_link 基準)。実機は車体前方マウントなので、
        # /scan をそのまま車体中心の点群として扱うと格子も地図照合も
        # このぶん前後にずれる。sim は車体中心から射出しているので 0。
        d('lidar_mount_x_m', 0.0)
        d('lidar_mount_y_m', 0.0)
        d('lidar_mount_yaw_rad', 0.0)
        d('opponent_radius_m', 0.14)
        d('use_camera_corridor', True)
        d('publish_grid', True)

        # --- 地図スキャンマッチングによる自己位置補正 ---
        # 推測航法だけだと 1 周で 1m 級にずれ、蛇行コースでは隣の逆走レーンに
        # 参照ラインが吸着する。壁の位置は図面で分かっているので、LiDAR を
        # その地図に合わせて位置を締める (外部測位ではなく車載センサ+事前地図)。
        d('use_scan_matching', True)
        # --- 対地速度の観測器 (カメラの対地速度が無いとき) ---
        # 車輪速は空転で過大になる (sim を真値なしにしたら attack で 2.6 倍)。IMU の前後加速度で
        # 予測し、予測に近い車輪速だけで補正する。LiDAR の位置補正の進行方向成分でも速度を直す
        d('imu_forward_axis', 'x')          # /imu/data_raw の前向きの軸 (x|y|-x|-y)
        # 実機の RPM は 1 パルス 3 cm と粗く、20 Hz の 1 メッセージが「0 か 0.62 m/s」になる。
        # そのまま観測器へ入れると空転判定 (obs_slip_gate) が毎周期ばたつき、進んだ距離が
        # 25 % ずれた (実機 2026-10-10、目印で実測)。この窓 [s] のパルスをならして速度にする。0 = ならさない (sim)
        d('wheel_speed_window_s', 0.0)
        # 車輪速を LiDAR の景色の動きと突き合わせる (実機だけ有効にする)。車輪が進んだと言う距離ぶん
        # 景色が動いておらず、動いていない仮説のほうがはっきり合うとき、車輪速を 0 として扱う
        d('stall_check', False)
        # 車輪速が 0 のままこの秒数つづいたら、加速度の積分をやめて速度 0 とみなす (0 = 無効、sim)。
        # 実機 2026-10-10: IMU が一瞬切れて再接続した直後、静止中に速度が 4.6 m/s へ暴走した
        d('zero_wheel_stop_s', 0.0)
        # false: IMU の加速度を速度の計算に使わない (車輪速だけ)。実機 2026-10-10 に 3 回、加速度の積分が
        # 空転とみなした枝に入ったまま戻らず、速度が 4〜7 m/s へ暴走して自己位置を失った
        d('use_accel_speed', True)
        d('stall_flag', False)             # true: /fusion/stalled に出すだけ (車輪速は触らない)。スタック判定用
        d('stall_baseline_s', 1.0)
        # 基準のスキャンから景色がこれ以上変わっていれば「動いている」を /fusion/scene_moving に出す (stall_flag が true のとき)。
        # 地図との照合が直線で前後に位置を引き戻すと、位置の窓だけのスタック判定 (no_progress) が走行中に立つ
        # (✎ 2026-10-29 実機 3 周の形: 走っているのに 4 回後退した)。そのときの変化は 25〜1500 mm、
        # モータが回らず止まっていた 27 秒は 12〜14 mm (prog1029/scene.py)
        d('scene_moving_min_m', 0.02)
        # 正面の景色だけで見る速い判定 (front_still)。窓 0.4 秒 × 2 回連続 = 約 1 秒で立つ
        d('stall_front_window_s', 0.4)
        # 止められているあいだ、融合の速度を 0 にして位置を進めない (stall_flag が true のとき)。
        # 速度制御は実速度 0 を見てスロットルを足す。位置が壁の外へ流れていくのも防ぐ
        d('stall_freeze', True)
        # 位置の推定を地図の外周の内側に留める (コースは壁で囲まれていて外へは出られない)
        d('pose_clamp', True)
        d('pose_clamp_inset_m', 0.10)
        d('obs_wheel_gain', 0.25)           # 車輪速を信じるときの補正率 (1 周期あたり)
        d('obs_wheel_gain_slip', 0.02)      # 空転・滑走とみなしたときの補正率
        d('obs_slip_gate', 0.35)            # 予測との差がこれ [m/s] ＋ 15 % を超えたら空転・滑走とみなす
        # ✎ 2026-11-07: 空転・滑走とみなし続ける上限 [s]。-1 = 自動 (stall_flag = 回転センサなしの車なら 0.5、それ以外は無制限)。
        #   回転センサが無い車の「車輪速」はスロットルからの見積もりで、空転は測れない。sim (m05real・外周 v1.0) で L2 の照合が
        #   後ろへずれて速度が 0.1 まで引かれ、見積もりとの差が門を超えたまま空転扱いが続き (補正 0.02)、融合が 2.5 m 遅れて
        #   北東の壁に当たった。実機 10/29 の「L2 で融合の速度が 0.1 に落ちて 2.2 m/s で壁」と同じ形
        d('obs_spin_max_s', 0.0)    # ✎ 11/7 夜: なぜ 5 回の結果、表層の対策なので既定は無効 (真因は窓の植木算・照合)
        # ✎ 2026-11-07: 回転センサなしの車で、前進のスロットルの見積もりが 0.3 m/s を超えている間は融合の速度をその何倍より下げない
        #   (-1 = 自動: stall_flag なら 0.5、それ以外は使わない)。sim (傾き 0.7 度) で北の直線の照合が後ろへずれ、前進中なのに
        #   融合の速度が -0.5 m/s になって oscillation のスタック判定 → 後退した。止められているときは stall_freeze が 0 にする
        d('obs_min_ratio_nowheel', 0.0)    # ✎ 11/7 夜: なぜ 5 回の結果、表層の対策なので既定は無効 (真因は窓の植木算・照合)
        # ✎ 2026-11-07: 照合に使う点のうち、正面 ±match_front_cone_deg で match_front_far_m より遠いものを落とす (0 = 使わない)。
        #   LiDAR が前下がり (実機 0.6〜0.8 度・高さ 8 cm) だと、ビームは約 4 m 先から壁の下 (30 mm) をくぐり、5〜7 m 先の床に当たる。
        #   床の線は車と一緒に動く「正面の壁」に見え、長い直線で照合を前後にずらしていた (sim: 北の直線で 1.1〜1.5 m)。横の壁は残る
        d('match_front_far_m', 0.0)
        d('match_front_cone_deg', 12.0)
        # ✎ 2026-12-27: 車輪速 (スロットルからの見積もり) の倍率を、LiDAR が前後を直した量から走りながら学ぶ (1/m、0 = 学ばない)。
        #   sim で実車の速さが見積もりと ±15% 違うと、融合の速さも 12〜15% ずれたまま最後まで直らなかった (11/8 本番の
        #   「北の直線で 1 割遅れ → 北東の角で復帰」と同じ形)。直した量の合計は推測航法のずれの合計と等しいので、
        #   倍率 ×= exp(率 × 前へ直した量) を続ければ、ずれが 0 になる倍率に落ち着く
        d('wheel_scale_learn_gain', 0.0)
        d('wheel_scale_min', 0.75); d('wheel_scale_max', 1.30)
        d('wheel_scale_corr_max_m', 0.10)  # 1 回の直しで使う上限。11/8 本番の録画の再生: 率 0.05・0.3 m は倍率が 1.10〜1.17 で揺れて再位置決めが増え、0.03・0.10 m は 1.09 に落ち着いた
        d('obs_match_gain', 0.3)            # スキャンマッチの進行方向の補正 → 速度 (1/s)
        # 旋回中は 速度 = 横加速度 / ヨーレート (向心加速度)。車輪が空転していても使える
        d('obs_turn_min_rate', 0.6)         # これ [rad/s] 以上のヨーレートのときだけ使う
        d('obs_turn_gain', 0.15)            # 補正率 (1 周期あたり)
        # カメラの対地速度を採用する条件 (観測器の速度との整合)
        d('gs_max_diff', 0.5)               # 差がこれ [m/s] 以上なら不採用
        d('gs_min_ratio', 0.5)              # 観測器の速度のこの割合未満なら不採用
        d('map_file', '')                  # 空なら minicar_sim の course.py から取る
        # 向かってくる車を塊の動きで見つけて /fusion/oncoming [距離, 近づく速さ, 車から見た向き] に出す (決勝用、12/31)
        d('oncoming_detect', False)
        d('match_rate_hz', 5.0)            # 毎周期やる必要はない
        d('match_min_fit', 0.55)           # これ未満の適合度は採用しない
        d('match_alpha', 0.5)              # 補正の適用率 (1.0 で即時、飛びを防ぐ)
        d('match_max_correction_m', 0.6)   # 1 回で動かす上限
        # 適合度が match_min_fit 未満でも、探索結果で壁から match_inlier_tol_m 以内に乗る点の割合がこれ以上なら採る (0 = 使わない)。
        # 適合度は頭打ちした距離の二乗平均なので、地図に無い物が点の 2 割を占めるだけで 0.55 を割る。2026-10-12 実機: 東の折り返しの
        # 出口で照合の 8 割が不採用 (探索は誤差 0.39 → 0.06 m に戻せていた) → 出口で毎周 北へ 0.2〜0.7 m ずれた
        d('match_min_inlier', 0.0)
        d('match_inlier_tol_m', 0.10)
        # 探索結果を進行方向へ ±0.12 m ずらしてもコストがこれだけ増えないなら、前後は決まらないとみて横方向と向きだけ直す (0 = 使わない)
        d('match_along_min_gain', 0.0)
        # ✎ 2026-10-29: 前後だけの広い探索。L2 西行きで東の U ターンを出たあと 1.5 m 遅れ、search() の届く ±0.45 m を
        # 超えて戻れなかった (正面の壁・仕切りの端は LiDAR に数 cm で見えていた)。照合した姿勢を進行方向に ±これ [m] ずらして
        # コストを比べ、はっきり良い所があれば前後だけ寄せる。0 で無効
        d('match_along_search_m', 0.0)
        # ✎ 2026-11-08 昼: 正面の壁で前後を直す。車輪速センサが無く速さはスロットルからの見積もりなので、通路の中で前後が
        # ±0.6〜1.1 m ずれる (11/8 試走、U ターン入口の行き過ぎ・早曲がり)。照合のコストは横の壁の点が大半で、0.4 m を超えた前後の
        # ずれには効かない。正面 ±cone の数本の距離 (実測) と、今の姿勢から地図で引いた距離 (予測) を 1 本ずつ比べ、そろって
        # 同じだけ食い違っていれば (平らな地図の壁を見ている)、その差で前後だけ直す。2 回続けて同じ向きの差のときだけ採る。0 で無効
        d('front_along_gain', 0.0)
        d('front_along_cone_deg', 3.0)
        d('front_along_rays', 5)
        d('front_along_min_m', 0.4)
        d('front_along_max_range_m', 3.8)
        d('front_along_max_corr_m', 1.2)
        d('front_along_spread_m', 0.08)
        d('front_along_min_incid', 0.7)
        d('match_along_search_step_m', 0.1)
        d('match_along_search_min_m', 0.3)     # これ未満のずれは通常の照合に任せる
        d('match_along_search_ratio', 0.6)     # 最良のコストが今の位置のこれ倍未満のときだけ採る (通路で前後が決まらないときは採らない)
        d('match_along_search_excl_m', 0.4)    # 2 番目の谷は最良からこれ以上離れた所で探す
        d('match_along_search_ratio2', 0.8)    # 最良がその 2 番目のこれ倍未満 (一意) のときだけ採る
        # 照合に使う点から、外周の壁の外 (壁からこの距離以上) に落ちる点を除く (0 = 除かない)。外周の壁は低く、LiDAR は
        # その上を越えて会場の壁や物を拾う (2026-10-12 実機: トンネルの中から見た点の 1 割)。地図に載せようがない点が適合度を
        # 下げ、東の折り返しの出口で照合の 8 割が不採用になっていた (本当の姿勢での適合度 0.50 → 除くと 0.70)
        d('match_drop_beyond_m', 0.0)
        # 照合の地図に足す壁 [x0, y0, x1, y1, ...] (m)。図面の壁 (course.WALLS_M) に無いが LiDAR には見える物
        # (トンネルの内壁など、tools/realcar_run/offmap.py で録画から拾う)。走路の壁 (計画・sim の当たり) には足さない
        d('match_extra_walls', [0.0])
        # --- 見失ったときの再位置決め (広域探索) ---
        # 通常のスキャンマッチは ±0.45 m しか探さず、1 回の補正も 0.6 m まで。
        # 他車に押されて一気に 1 m 以上ずれると戻れず、ずれた位置でルートと
        # 仮想の壁を引いて逆走した (2026-09-28 sim、ゴースト 1.2 倍速: 押された後
        # 最大 700 s・中央 2.5 m ずれたまま)。自己位置が疑わしいときだけ、
        # 現在の推定のまわりを広く探し、一意に決まったときだけ飛ばす。
        d('reloc_enable', True)
        d('reloc_doubt_fit', 0.70)         # 適合度がこれ未満なら疑う
        d('loc_doubt_fit', 0.55)           # /fusion/loc_doubt (MPPI が速さを抑える) を出す適合度
        d('reloc_ng_run', 3)               # 通常のマッチがこれだけ続けて不採用なら疑う
        d('reloc_shock_accel', 20.0)       # [m/s^2] 水平加速度がこれ以上 (衝突・押された) なら疑う
        d('reloc_shock_hold_s', 3.0)       # 衝撃のあと疑い続ける時間
        d('reloc_period_s', 1.0)           # 広域探索の最短間隔 (別スレッドで回す)
        d('reloc_radius_m', 2.0)           # 探索半径
        d('reloc_yaw_range_rad', 0.35)     # ヨーの探索幅 (ヨーはジャイロ+地磁気で持つので狭くてよい)
        d('reloc_min_fit', 0.75)           # 採用する適合度
        d('reloc_fit_margin', 0.15)        # 2 番目の候補との適合度の差がこれ未満なら曖昧として捨てる
        d('reloc_min_jump_m', 0.25)        # 今の推定からこれ以上離れているときだけ飛ばす
        # ✎ 2026-11-08 (なぜ 5 回): 車は瞬間移動しないので、最後に通常の照合が当たってから進んだ距離で起こりうるずれより大きく
        #   飛ぶ再位置決めは捨てる (許す飛び = base + per_m × 進んだ距離)。衝撃のあと (reloc_shock_*) は従来どおり。
        #   sim 段 2: L3 東行きで坂の切れ目越しに L2 が見え、推測航法 0.13 m のずれのときに L2 へ 2.57 m 飛んで (適合度 0.81・2 番目 0.65)、
        #   仕切りに当たった。0 以下で使わない
        d('reloc_jump_base_m', 0.5)
        d('reloc_jump_per_m', 0.2)
        # ✎ 2026-11-08 昼: 前後の飛びは別に許す。車輪速センサが無く速さはスロットルからの見積もりなので、通路の中で前後は
        # 走った距離の 2〜3 割ずれる。横だけ直した照合 (通路) は前後を確かめていないので、前後まで決まった照合からの距離で測る。
        # 11/8 試走で L2 西端の行き過ぎ (融合が 1〜2 m 遅れ) の正しい再位置決めを 13 回捨てていた。0 なら従来どおり (前後も横も同じ制限)
        d('reloc_jump_along_per_m', 0.35)
        d('reloc_min_dyaw_rad', 0.14)      # 位置が近くても、向きがこれ以上ずれていれば直す (約 8 度)
        # 向きの大きなずれ用の探し方 (✎ 2026-09-28)。強い衝突の後に向きが 33 度ずれたまま 130 s 戻らなかった
        # (3 台の sim)。上の探し方 (±20 度) では向き 25〜50 度のずれを 52 回中 16 回しか直せず、1 回は誤った
        # 位置を採った。向きを ±60 度に広げ位置を 1.0 m に絞ると 52/52、1 回 33 ms で同じ。ただし位置が
        # 1 m より大きくずれた場面で誤ることがあるので、適合度 0.85 以上だけ採る (位置 0.5〜2 m の 66 回で誤り 0)。
        # 疑わしい間は、上の探し方とこれを交互に使う
        d('reloc_wide_yaw_range_rad', 1.05)
        d('reloc_wide_radius_m', 1.0)
        d('reloc_wide_min_fit', 0.85)
        # 半径 reloc_radius の探索がこの回数続けて外れたら、地図全体から位置だけを探す (向きは今の推定 ± reloc_yaw_range)。
        # 正面衝突で押し戻される間も車輪は前へ回り、推定が 4 m 以上前へ進んで 5.3 m ずれたまま戻れなかった (ocs、✎ 2026-10-02)。
        # 向きはジャイロで 1〜3 度しかずれないので、位置だけなら全域でも探せる。0 で使わない
        d('reloc_global_after', 4)
        d('reloc_global_min_fit', 0.85)
        # 強い衝撃 (正面衝突・強く押された) のあとは、半径の探索の外れを待たずに早めに全域を探す。|a| 157 m/s² の衝突で 3.2 m ずれ、
        # 全域の再位置決めまで 7 s 走って逆走し、約 3 周を失った (3 台戦 valI 014 の青、✎ 2026-10-05)
        d('reloc_hard_shock_accel', 50.0)
        d('reloc_hard_shock_hold_s', 6.0)
        d('reloc_global_after_hard', 2)
        # 仮想の壁は、自己位置が確かなとき (通常のマッチが続けてこの回数採用され、
        # 疑いが無い) だけ置く。ずれた位置で置くと実際の走路をふさぎ、逆走の原因になる
        d('keepout_confirm_n', 3)

        # --- 進入したくない路面 (仮想の壁) ---
        # ④滑り板 (低μ) と ⑦でこぼこ道 は「通れるが通りたくない」領域。
        # ルートを外側に寄せるだけでは、追従誤差 (実測 最大0.34m) で
        # 端を踏む (実測 低μ 6.2% / でこぼこ 2.9%)。地図と自己位置が
        # 分かっているので、その境界を占有格子に仮想の壁として置き、
        # プランナに能動的に避けさせる。自己位置が怪しいとき
        # (スキャンマッチの適合度が低い) は置かない。
        d('use_keepout_areas', True)
        d('keepout_names', ['MU_LOW', 'ROUGH'])
        d('keepout_min_fit', 0.5)
        # 測距の点のうち地図の壁から この距離以内 を「地図の壁」(98) に分ける (0 で使わない)。
        # 自己位置が確かなとき (keepout と同じ条件) だけ。MPPI は残りの点 (100) だけで他車を切り出す
        d('map_wall_tol_m', 0.12)
        # スキャンが姿勢より古いぶん [s]。速いと壁が進行方向の先にずれて見える (実機 1.8 m/s で約 0.2 m = 約 0.11 s)。
        # 地図の壁の印を付けるときだけ、この時間ぶん手前の姿勢で照らす (0 = 補正しない)
        d('scan_latency_s', 0.0)
        # 地図照合は「スキャンを撮った時刻の姿勢」から探す (撮ってから今までに進んだぶんを速度とジャイロで戻す)。
        # 無いと、今の姿勢に古いスキャンを合わせるので、照合のたびに位置が 速度 × 古さ だけ後ろへ引かれる
        # (2026-10-14 sim: 2.8 m/s で 0.05〜0.11 m の遅れ。実機 10/12 は速度の見積もりが 15% 速く、打ち消されて見えていなかった)。
        # 古さ = 今 − スキャンのスタンプ + scan_latency_s
        d('match_motion_comp', True)
        # ✎ 2026-12-31: 格子に入れる LiDAR の点を、測った時の車の位置から今の位置へずらす。A1M8 は次のスキャンまで 0.14 s 空き、
        # 4 m/s では壁が最大 0.6 m 遠くに見える。古さは照合と同じ (今 − スタンプ + scan_latency_s)
        d('grid_motion_comp', False)
        # ✎ 2026-12-31: 「位置が怪しいか」を、確かめてから進んだ距離で決めて /fusion/pose_sure に出す (pose_confidence.py)。
        # MPPI の line_sight が使う。pose_speed_err は速さの見積もりの誤差 (回転センサなし 0.25、後輪センサは実測値)
        # ✎ 2027-01-02: 合格点と誤差の見込みを厳しくし、前の景色が地図と違えば怪しいに戻す。0.0005 / 0 / 0.14 で変更前と同じ
        d('pose_confirm', False)
        d('pose_speed_err', 0.25)
        d('pose_err_limit_m', 0.15)
        d('pose_min_gain', 0.001)          # 前後の決まりやすさがこれ未満の照合では、確かめたことにしない
        d('pose_view_bad_ratio', 0.30)     # 前方 ±40 度で、地図と違う線の割合がこれを超えたら怪しい (0 = 使わない)
        d('pose_view_tol_m', 0.20)         # 「違う」と数える差 [m]

        p = self.get_parameter
        self.rate = float(p('rate_hz').value)
        self.timeout = float(p('data_timeout_s').value)
        self.age_grace = float(p('health_age_grace_s').value)
        self.max_age = float(p('max_age_s').value)
        self.max_age_scan = float(p('max_age_scan_s').value)
        self.max_age_cam = float(p('max_age_camera_s').value)
        self.n_dropped = 0
        self.use_mag = bool(p('use_magnetometer').value)
        self.mag_nom = float(p('mag_nominal_ut').value)
        self.mag_tol = float(p('mag_magnitude_tol').value)
        self.mag_max_inno = math.radians(float(p('mag_max_innovation_deg').value))
        self.mag_decl = math.radians(float(p('mag_declination_deg').value))
        self.auto_hi = bool(p('auto_hard_iron').value)
        self.tf_broadcaster = None
        if bool(p('publish_tf').value):
            from tf2_ros import TransformBroadcaster
            self.tf_broadcaster = TransformBroadcaster(self)
        self.tof_r = float(p('tof_hit_radius_m').value)
        self.sonar_r = float(p('sonar_hit_radius_m').value)
        self.lidar_r = float(p('lidar_hit_radius_m').value)
        self.lidar_free_step = math.radians(float(p('lidar_free_step_deg').value))
        self.lidar_hit_step = math.radians(float(p('lidar_hit_step_deg').value))
        self.match_step = math.radians(float(p('scan_match_step_deg').value))
        self.lidar_mx = float(p('lidar_mount_x_m').value)
        self.lidar_my = float(p('lidar_mount_y_m').value)
        self.lidar_myaw = float(p('lidar_mount_yaw_rad').value)
        self.opp_r = float(p('opponent_radius_m').value)
        self.use_corridor = bool(p('use_camera_corridor').value)
        self.pub_grid_on = bool(p('publish_grid').value)
        self.use_match = bool(p('use_scan_matching').value)
        self.match_period = 1.0 / max(0.5, float(p('match_rate_hz').value))
        self.wheel_win = float(p('wheel_speed_window_s').value)
        self.stall_check = bool(p('stall_check').value)
        self.stall_flag = bool(p('stall_flag').value)
        self.zero_wheel_stop = float(p('zero_wheel_stop_s').value)
        self.use_accel_speed = bool(p('use_accel_speed').value)
        self._wheel_nonzero_t = 0.0
        self._t_imu_raw = 0.0
        self.stall_base = float(p('stall_baseline_s').value)
        self.scene_move_min = float(p('scene_moving_min_m').value)
        self.stall_front_win = float(p('stall_front_window_s').value)
        self.stall_freeze = bool(p('stall_freeze').value)
        self.pose_clamp = bool(p('pose_clamp').value)
        self.pose_clamp_inset = float(p('pose_clamp_inset_m').value)
        self._fs_prev = None          # front_still の基準のスキャン
        self._fs_t = 0.0
        self._fs_ds = 0.0
        self._fs_dyaw = 0.0
        self._fs_n = 0
        self.stalled_front = False
        self._clamp_warn_t = 0.0
        self.stalled = False
        self.scene_moving = False
        self._stall_prev = None
        self._stall_t = 0.0
        self._stall_ds = 0.0          # 基準のスキャンからの車輪の走行距離 (絶対値の和)
        self._stall_dyaw = 0.0        # 同じく向きの変化
        self._stall_n = 0
        self._wheel_hist = collections.deque()
        self.imu_fwd = str(p('imu_forward_axis').value)
        self.obs_k = float(p('obs_wheel_gain').value)
        self.obs_k_slip = float(p('obs_wheel_gain_slip').value)
        self.obs_gate = float(p('obs_slip_gate').value)
        _sm = float(p('obs_spin_max_s').value)
        self.obs_spin_max = _sm if _sm >= 0.0 else (0.5 if bool(p('stall_flag').value) else 0.0)
        self._spin_t = 0.0             # 空転扱いが続いている時間
        self.match_front_far = float(p('match_front_far_m').value)
        self.match_front_cone = math.radians(float(p('match_front_cone_deg').value))
        _mr = float(p('obs_min_ratio_nowheel').value)
        self.obs_min_ratio = _mr if _mr >= 0.0 else (0.5 if bool(p('stall_flag').value) else 0.0)
        self.obs_k_match = float(p('obs_match_gain').value)
        self.ws_gain = float(p('wheel_scale_learn_gain').value)
        self.ws_lo, self.ws_hi = float(p('wheel_scale_min').value), float(p('wheel_scale_max').value)
        self.ws_cmax = float(p('wheel_scale_corr_max_m').value)
        self.ws_k = 1.0
        self._ws_logged = 1.0
        self.obs_turn_rate = float(p('obs_turn_min_rate').value)
        self.obs_k_turn = float(p('obs_turn_gain').value)
        self.gs_max_diff = float(p('gs_max_diff').value)
        self.gs_min_ratio = float(p('gs_min_ratio').value)
        self.gs_rejects = 0                # 陽性対照: カメラの対地速度を捨てた周期数
        self.match_min_fit = float(p('match_min_fit').value)
        self.match_alpha = float(p('match_alpha').value)
        self.match_max_corr = float(p('match_max_correction_m').value)
        self.use_keepout = bool(p('use_keepout_areas').value)
        self.keepout_names = list(p('keepout_names').value or [])
        self.keepout_min_fit = float(p('keepout_min_fit').value)
        self.map_wall_tol = float(p('map_wall_tol_m').value)
        self.scan_latency = float(p('scan_latency_s').value)
        self.match_motion_comp = bool(p('match_motion_comp').value)
        self.grid_comp = bool(p('grid_motion_comp').value)
        self.conf = (PoseConfidence(float(p('pose_speed_err').value), float(p('pose_err_limit_m').value),
                                    min_gain=float(p('pose_min_gain').value),
                                    view_bad_ratio=float(p('pose_view_bad_ratio').value))
                     if bool(p('pose_confirm').value) else None)
        self.view_tol = float(p('pose_view_tol_m').value)
        self.match_min_inlier = float(p('match_min_inlier').value)
        self.match_drop_beyond = float(p('match_drop_beyond_m').value)
        # 調べもの用: 環境変数 MINICAR_MATCH_LOG にファイル名を入れると、照合 1 回ごとの数字を書き出す
        self._match_log = open(os.environ['MINICAR_MATCH_LOG'], 'w', buffering=1) if os.environ.get('MINICAR_MATCH_LOG') else None
        self.match_inlier_tol = float(p('match_inlier_tol_m').value)
        self.match_along_min_gain = float(p('match_along_min_gain').value)
        self.fa_gain = float(p('front_along_gain').value)
        self.fa_cone = math.radians(float(p('front_along_cone_deg').value))
        self.fa_rays = max(3, int(p('front_along_rays').value))
        self.fa_min = float(p('front_along_min_m').value)
        self.fa_max_rng = float(p('front_along_max_range_m').value)
        self.fa_max = float(p('front_along_max_corr_m').value)
        self.fa_spread = float(p('front_along_spread_m').value)
        self.fa_incid = float(p('front_along_min_incid').value)
        self.fa_prev = None          # 前回の差の、直したぶんを引いた残りの見込み
        self.n_front_along = 0
        self._walls_arr = None
        self.as_range = float(p('match_along_search_m').value)
        self.as_step = float(p('match_along_search_step_m').value)
        self.as_min = float(p('match_along_search_min_m').value)
        self.as_ratio = float(p('match_along_search_ratio').value)
        self.as_excl = float(p('match_along_search_excl_m').value)
        self.as_ratio2 = float(p('match_along_search_ratio2').value)
        self.n_along_search = 0
        self.keepout_areas = []
        if self.use_keepout:
            try:
                _d = sim_scripts_dir()
                if _d is None:
                    raise RuntimeError('minicar_sim の course.py が見つからない')
                sys.path.insert(0, _d)
                from course import GIMMICK_AREAS
                self.keepout_areas = [a for a in GIMMICK_AREAS
                                      if a[0] in self.keepout_names]
                self.get_logger().info(
                    f"進入回避領域: {[a[0] for a in self.keepout_areas]}")
            except Exception as e:      # noqa: BLE001
                # 明示的に有効化されたものが落ちるので warn ではなく error。
                self.get_logger().error(f"回避領域を読めません (回避なしで走る): {e}")
        self.matcher = None
        self._t_match = 0.0
        self.match_fit = 0.0
        self.n_match_ok = 0
        self.n_match_ng = 0
        self.match_ok_run = 0              # 通常のマッチが続けて採用された回数
        self.match_ng_run = 0              # 続けて不採用だった回数
        self.reloc_enable = bool(p('reloc_enable').value)
        self.reloc_doubt_fit = float(p('reloc_doubt_fit').value)
        self.loc_doubt_fit = float(p('loc_doubt_fit').value)
        self.reloc_ng_run = int(p('reloc_ng_run').value)
        self.reloc_shock = float(p('reloc_shock_accel').value)
        self.reloc_shock_hold = float(p('reloc_shock_hold_s').value)
        self.reloc_period = float(p('reloc_period_s').value)
        self.reloc_radius = float(p('reloc_radius_m').value)
        self.reloc_yaw_range = float(p('reloc_yaw_range_rad').value)
        self.reloc_min_fit = float(p('reloc_min_fit').value)
        self.reloc_jump_base = float(p('reloc_jump_base_m').value)
        self.reloc_jump_per = float(p('reloc_jump_per_m').value)
        self.reloc_jump_along_per = float(p('reloc_jump_along_per_m').value)
        self._dist_full = 0.0          # 最後に前後まで決まった照合が当たったときの走行距離
        self._dist_good = 0.0          # 最後に通常の照合が当たったときの走行距離
        self.reloc_margin = float(p('reloc_fit_margin').value)
        self.reloc_min_jump = float(p('reloc_min_jump_m').value)
        self.reloc_min_dyaw = float(p('reloc_min_dyaw_rad').value)
        self.reloc_wide_yaw = float(p('reloc_wide_yaw_range_rad').value)
        self.reloc_wide_radius = float(p('reloc_wide_radius_m').value)
        self.reloc_global_after = int(p('reloc_global_after').value)
        self.reloc_hard_shock = float(p('reloc_hard_shock_accel').value)
        self.reloc_hard_hold = float(p('reloc_hard_shock_hold_s').value)
        self.reloc_global_after_hard = int(p('reloc_global_after_hard').value)
        self._hard_shock_until = 0.0
        self.reloc_global_min_fit = float(p('reloc_global_min_fit').value)
        self.reloc_wide_min_fit = float(p('reloc_wide_min_fit').value)
        self._reloc_fail = 0               # 疑わしい間に続けて採れなかった回数 (奇数回目は向きを広げる)
        self.keepout_confirm = int(p('keepout_confirm_n').value)
        self._shock_until = 0.0
        self._t_reloc = 0.0
        self._reloc_lock = threading.Lock()
        self._reloc_busy = False
        self._reloc_result = None          # (pose0, 候補) を別スレッドが置く
        self.n_reloc = 0
        if self.use_match:
            try:
                _d = sim_scripts_dir()
                if _d is None:
                    raise RuntimeError('minicar_sim の course.py が見つからない')
                sys.path.insert(0, _d)
                from course import WALLS_M
                ex = [float(v) for v in p('match_extra_walls').value]
                extra = [tuple(ex[i:i + 4]) for i in range(0, len(ex) - 3, 4)]
                self.matcher = ScanMatcher(DistanceField(list(WALLS_M) + extra, res=0.02))
                self._walls_arr = np.asarray(list(WALLS_M) + extra, float)
                self.get_logger().info(
                    f"スキャンマッチ有効 (壁 {len(WALLS_M)} 枚の地図" + (f" + 足した壁 {len(extra)} 枚)" if extra else ")"))
            except Exception as e:      # noqa: BLE001
                self.get_logger().error(f"地図を読めないのでスキャンマッチ無効: {e}")
                self.use_match = False

        self.ekf = YawEkf(q_yaw=float(p('gyro_process_noise').value),
                          q_bias=float(p('bias_process_noise').value),
                          r_mag=math.radians(float(p('mag_sigma_deg').value)))
        self.hard_iron = HardIron()
        self.grid = LocalGrid(float(p('grid_x_min').value),
                              float(p('grid_x_max').value),
                              float(p('grid_y_min').value),
                              float(p('grid_y_max').value),
                              float(p('grid_res').value))

        # --- 入力の保持 (値, 受信時刻) ---
        now = self._now()
        self.t_gyro = self.t_wheel = self.t_mag = 0.0
        self.t_tof = self.t_sonar = self.t_lidar = self.t_cam = 0.0
        self.t_gs = 0.0
        self.gyro = 0.0
        self.wheel_speed = 0.0
        self._w_ds, self._w_n, self._w_used = 0.0, 0, True   # 前回の update() からの車輪の距離・個数
        self.wheel_period = 0.05          # /sensors/wheel_distance の公称周期 (20 Hz)
        self.ground_speed = 0.0
        self.ranges = {}          # name -> (angle, distance, max_range, radius)
        self.scan = None
        self.lane = None
        self.opponent = None
        self.t_opp = 0.0
        self.slip = 0.0
        self.speed = 0.0
        self.ax_imu = 0.0                 # IMU の前後加速度 [m/s^2]
        self.ay_imu = 0.0                 # IMU の横加速度 [m/s^2] (左が正)
        self.t_acc = 0.0
        self.imu_still = False
        self.still_seen = False
        self.acc_bias_f = self.acc_bias_l = 0.0   # 静止中に取った前後・左右の加速度の偏り
        self.acc_bias_n = 0
        self.obs_spin = False
        self.x = self.y = 0.0
        self.distance = 0.0
        self._pose_init = False
        self._reinit_after = 0.0
        self._last_predict = now
        self._mag_ok = False

        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(Float32, '/imu/yaw_rate', self.cb_gyro, 20)
        self.create_subscription(MagneticField, '/imu/mag', self.cb_mag, 10)
        self.create_subscription(Float32, '/sensors/wheel_distance',
                                 self.cb_wheel, 20)
        self.create_subscription(Float32, '/perception/ground_speed',
                                 self.cb_ground_speed, 10)
        self.create_subscription(Imu, '/imu/data_raw', self.cb_imu_raw, 50)
        self.create_subscription(Bool, '/imu/is_still', self.cb_still, 10)
        self.create_subscription(SurfaceState, '/surface_state/fast', self.cb_surface, 10)  # 滑り率を毎周期
        for topic, name, ang, mx in (
                ('/sensors/tof_left', 'tof_left', math.pi / 2, 1.3),
                ('/sensors/tof_right', 'tof_right', -math.pi / 2, 1.3),
                ('/sensors/tof_fl', 'tof_fl', math.pi / 4, 2.0),
                ('/sensors/tof_fr', 'tof_fr', -math.pi / 4, 2.0),
                ('/sensors/sonar_front', 'sonar', 0.0, 4.0),
                # 後方は超音波 1 本だけ。前方マウントの LiDAR は後ろが死角な
                # ので、占有格子の後ろ側はこのセンサだけが埋める
                # (後方45度 ToF を廃止したぶん、斜め後ろは未知のまま残る)。
                ('/sensors/sonar_rear', 'sonar_rear', math.pi, 2.0)):
            self.create_subscription(
                Range, topic,
                lambda m, n=name, a=ang: self.cb_range(m, n, a), sensor_qos)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, sensor_qos)
        # 位置の初期値だけ既存オドメトリから貰う (座標系を揃えるため)。
        # 以降は自前のデッドレコニングで進める。
        self.create_subscription(Odometry, '/odom', self.cb_odom_init, 10)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(OpponentInfo, '/opponent_info', self.cb_opp, 10)

        self.pub_odom = self.create_publisher(Odometry, '/fusion/odom', 20)
        # 融合の走行距離 (空転を除いた速度の積分)。lap_counter・zone_estimator が読む。
        # /distance (odometry_node) は車輪距離そのもので、空転の分だけ多く数える
        self.pub_dist = self.create_publisher(Float64, '/fusion/distance', 10)
        # レース開始の /odom/reset (race_manager、latched) で走行距離を 0 に戻す (odometry_node と同じ)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST)
        self.create_subscription(Bool, '/odom/reset', self.cb_reset, latched)
        self.pub_state = self.create_publisher(FusionState, '/fusion/state', 20)
        # 自己位置が疑わしい (再位置決めを回している) 間 True。変わったときと 0.5 s ごと。MPPI が速さを抑える
        # (✎ 2026-09-30: 他の車に押された後、自己位置が 1.8 m ずれたまま 2.9 m/s で逆向きに走って壁に当たった)
        self.pub_doubt = self.create_publisher(Bool, '/fusion/loc_doubt', 10)
        self.pub_sure = self.create_publisher(Bool, '/fusion/pose_sure', 10) if self.conf is not None else None
        self.onc = OncomingDetector() if bool(p('oncoming_detect').value) else None
        self._onc_t = None
        self.pub_onc = self.create_publisher(Float32MultiArray, '/fusion/oncoming', 10) if self.onc is not None else None
        self.pub_stalled = self.create_publisher(Bool, '/fusion/stalled', 10)
        self.pub_scene_moving = self.create_publisher(Bool, '/fusion/scene_moving', 10)
        # 再位置決めで飛ばした量 [m, rad] (MPPI が大きく飛んだ直後に止まる)
        self.pub_reloc_jump = self.create_publisher(Float32MultiArray, '/fusion/reloc_jump', 10)
        self._doubt_last = None
        self._t_doubt_pub = 0.0
        self.pub_map = self.create_publisher(OccupancyGrid, '/fusion/local_map', 1)

        self.create_timer(1.0 / self.rate, self.update)
        self.get_logger().info(
            f"SensorFusion started (地磁気={'使う' if self.use_mag else '使わない'}, "
            f"格子={self.grid.nx}x{self.grid.ny}@{self.grid.res}m)")

    # -----------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _fresh(self, t):
        """採用済みデータの stamp が新しいか。"""
        return (self._now() - t) < self.timeout

    def _stamp_s(self, header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def _accept(self, header, max_age=None):
        """
        タイムスタンプ基準で受け取るか判断する。

        戻り値: 採用するなら stamp[s]、古すぎるなら None。
        stamp が 0 (未設定) のときは受信時刻で代用する。
        """
        t = self._stamp_s(header)
        now = self._now()
        if t <= 0.0:
            return now
        age = now - t
        if age > (self.max_age if max_age is None else max_age):
            self.n_dropped += 1
            return None
        # 未来のスタンプ (別クロック) は現在時刻に丸める
        return min(t, now)

    # -----------------------------------------------------------------
    def cb_gyro(self, msg: Float32):
        now = self._now()
        dt = now - self._last_predict
        self._last_predict = now
        self.gyro = float(msg.data)
        self.t_gyro = now
        self.ekf.predict(self.gyro, dt)
        if 0.0 < dt < 0.5:
            self._stall_dyaw += self.gyro * dt
            self._fs_dyaw += self.gyro * dt

    def cb_mag(self, msg: MagneticField):
        t = self._accept(msg.header)
        if t is None:
            return
        self.t_mag = t
        if not self.use_mag:
            self._mag_ok = False
            return
        bx = msg.magnetic_field.x * 1e6      # T → uT
        by = msg.magnetic_field.y * 1e6
        if self.auto_hi:
            self.hard_iron.add(bx, by)
            if not self.hard_iron.ready:
                self._mag_ok = False
                return
            bx, by = self.hard_iron.corrected(bx, by)
        mag = math.hypot(bx, by)
        # ① 磁場の大きさが期待から外れていたら鉄骨などの擾乱とみなす
        if abs(mag - self.mag_nom) > self.mag_tol * self.mag_nom:
            self._mag_ok = False
            return
        # ② 残差が大きすぎるものも棄却 (EKF 内でゲート)
        z = wrap_pi(mag_heading(bx, by) + self.mag_decl)
        self._mag_ok = self.ekf.update_heading(
            z, max_innovation=self.mag_max_inno)

    def cb_wheel(self, msg: Float32):
        # /sensors/wheel_distance は「前回のメッセージからの走行距離の増分 [m]」
        # (arduino_bridge も vehicle_sim も同じ。odometry_node はこれを積算する)。
        # 以前はこの値をそのまま速度として使っており、20 Hz なら実速度の 1/20 に
        # なっていた (9/27: 実速度 3.0 m/s で 0.15)。受信間隔で割って速度にする
        now = self._now()
        self._stall_ds += abs(float(msg.data))
        self._fs_ds += abs(float(msg.data))
        dt = now - self.t_wheel if self.t_wheel > 0.0 else 0.0
        self.t_wheel = now
        if dt < 0.01 or dt > 0.3:
            dt = self.wheel_period         # 初回・途絶明けは公称の周期
        else:
            # 受信間隔は通信で揺れるので、周期を平滑して使う
            self.wheel_period += 0.1 * (dt - self.wheel_period)
        if self.wheel_win > 0.0:
            h = self._wheel_hist
            h.append((now, float(msg.data)))
            while h and now - h[0][0] > self.wheel_win:
                h.popleft()
            # ✎ 2026-11-07: 窓の両端の 2 つを残すので、20 Hz・0.3 s なら 7 個 (0.35 s ぶんの距離) を 0.3 s で割っていた
            #   = 常に 1/6 (+16.7%) 速かった (sim: 真 0.80 に融合 0.95)。照合の前後の補正がそれを打ち消していたので見えなかった。
            #   メッセージ 1 つが受け持つ時間 (平滑した受信周期) × 個数で割る
            self.wheel_speed = sum(x[1] for x in h) / max(1e-3, len(h) * self.wheel_period)
        else:
            # 前回の update() のあとに届いたメッセージをまとめて速度にする (15 Hz の周期に 20 Hz で 1〜2 個届く)。
            # ✎ 2026-12-28: 最後の 1 個だけを使っていた。1 個ごとの距離は送り側の周期の揺れで ±3 割ばらつくので、
            #   小さい回ばかりを拾う時間が続くと低く偏った (sim の後輪センサで 真 2.4 m/s に −0.13)
            if self._w_used:
                self._w_ds, self._w_n, self._w_used = 0.0, 0, False
            self._w_ds += float(msg.data)
            self._w_n += 1
            self.wheel_speed = self._w_ds / max(1e-3, self._w_n * self.wheel_period)
        if self.wheel_speed > 0.0:
            self.wheel_speed *= self.ws_k

    def _learn_wheel_scale(self, along):
        """LiDAR が前 (+)・後 (−) へ直した量 [m] から車輪速の倍率を学ぶ。パラメータ wheel_scale_learn_gain の説明"""
        if self.ws_gain <= 0.0 or self.speed < 0.5 or self.wheel_speed < 0.3 or self.stalled_front or self._now() < self._shock_until:
            return
        c = max(-self.ws_cmax, min(self.ws_cmax, along))
        self.ws_k = max(self.ws_lo, min(self.ws_hi, self.ws_k * math.exp(self.ws_gain * c)))
        if abs(self.ws_k - self._ws_logged) >= 0.03:
            self._ws_logged = self.ws_k
            self.get_logger().info(f'車輪速の倍率 {self.ws_k:.2f} (走行 {self.distance:.1f} m)')

    def _update_stall(self, now, ok_lidar):
        """車輪が進んだと言うのに LiDAR の景色が動いていなければ self.stalled を立てる。"""
        if not ok_lidar or self.scan is None:
            self._stall_prev = None
            self._fs_prev = None
            self.stalled = False
            self.stalled_front = False
            self.scene_moving = False
            return
        self._update_stall_front(now)
        if self._stall_prev is None:
            self._stall_prev = np.asarray(self.scan.ranges, dtype=float)
            self._stall_t, self._stall_ds, self._stall_dyaw = now, 0.0, 0.0
            return
        if now - self._stall_t < self.stall_base:
            return
        r_now = np.asarray(self.scan.ranges, dtype=float)
        moved, dyaw = self._stall_ds, self._stall_dyaw
        res_still, res_moved, n = stall_evidence(self._stall_prev, r_now, self.scan.angle_min,
                                                 self.scan.angle_increment, moved)
        self._stall_prev = r_now
        self._stall_t, self._stall_ds, self._stall_dyaw = now, 0.0, 0.0
        self.scene_moving = n >= 40 and res_still >= self.scene_move_min
        if moved < 0.08:
            # 車輪が回っていない (本当に止まっているか、止められて誤パルスも出ていない) → 判断材料なし
            self._stall_n = 0
            self.stalled = False
            return
        if n >= 40 and abs(dyaw) <= 0.05 and res_moved > 0.03 and res_still < 0.4 * res_moved:
            self._stall_n += 1
        else:
            # 景色が足りない・旋回中・どちらとも言えない (壁沿いの直線) は「止められていない」に倒す。
            # 前の状態を保つと、待機中に立った判定が発進後も残る
            self._stall_n = 0
        was = self.stalled
        self.stalled = self._stall_n >= 2
        if self.stalled != was:
            self.get_logger().warn(
                f"車輪速と LiDAR の食い違い: {'止められている (車輪速を 0 とみなす)' if self.stalled else '解消'}"
                f" (車輪 {moved:.2f} m / 景色の食い違い 静止 {res_still*1000:.0f} mm・前進 {res_moved*1000:.0f} mm)")

    def _update_stall_front(self, now):
        """正面の測距が変わらないのに車輪は進んだと言う → self.stalled_front。"""
        r_now = np.asarray(self.scan.ranges, dtype=float)
        if self._fs_prev is None:
            self._fs_prev, self._fs_t, self._fs_ds, self._fs_dyaw = r_now, now, 0.0, 0.0
            return
        if now - self._fs_t < self.stall_front_win:
            return
        moved, dyaw = self._fs_ds, self._fs_dyaw
        d, n = front_still(self._fs_prev, r_now, self.scan.angle_min, self.scan.angle_increment)
        self._fs_prev, self._fs_t, self._fs_ds, self._fs_dyaw = r_now, now, 0.0, 0.0
        hit = moved >= 0.12 and abs(dyaw) <= 0.05 and n >= 10 and d < max(0.012, 0.12 * moved)
        self._fs_n = self._fs_n + 1 if hit else 0
        was = self.stalled_front
        self.stalled_front = self._fs_n >= 2
        if self.stalled_front != was:
            self.get_logger().warn(
                f"正面の景色が動かない: {'止まっている (速度 0・位置を進めない)' if self.stalled_front else '解消'}"
                f" (車輪 {moved:.2f} m / 正面の変化 {d*1000:.0f} mm・{n} 点)")

    def cb_reset(self, msg: Bool):
        if msg.data:
            self.distance = 0.0
            self._dist_good = 0.0
            self._dist_full = 0.0
            if self.conf is not None:
                self.conf.lose()
            if self.onc is not None:
                self.onc.reset()
            self.ws_k = self._ws_logged = 1.0      # 学んだ倍率は 1 回の走行の中だけで使う
            # スタート位置へ置き直してからの発進: 待機中に運ばれて流れた位置を捨て、
            # odometry_node がリセットを済ませた後の /odom から取り直す (実機 2026-10-10。
            # 置いてすぐ発進できるよう、スタックは置く前から起動しておく)
            self._pose_init = False
            self._reinit_after = self._now() + 0.15
            self._reloc_epoch = getattr(self, '_reloc_epoch', 0) + 1
            self._reloc_result = None
            self._stall_n = 0
            self.stalled = False
            self._stall_prev = None
            self._fs_n = 0
            self.stalled_front = False
            self._fs_prev = None
            self.match_ng_run = 0
            self._reloc_fail = 0

    def cb_still(self, msg: Bool):
        self.still_seen = True
        self.imu_still = bool(msg.data)

    def cb_imu_raw(self, msg: Imu):
        # IMU が途切れて再接続した直後の値は使わない: 偏りを取り直すまで加速度を外す
        t_raw = self._now()
        if self.still_seen and self._t_imu_raw > 0.0 and t_raw - self._t_imu_raw > 0.5:
            self.acc_bias_n = 0
            self.t_acc = 0.0
        self._t_imu_raw = t_raw
        a = msg.linear_acceleration
        ax = self.imu_fwd.lstrip('-')
        sgn = -1.0 if self.imu_fwd.startswith('-') else 1.0
        # 前が x なら左は y、前が y なら左は -x (右手系・z 上)
        fwd, left = (a.x, a.y) if ax == 'x' else (a.y, -a.x)
        # 基板の取付の傾きで、静止していても重力が前後・左右に写る (実機 10/10: 前 1.29 m/s²)。
        # そのまま積むと静止中に速度が 4 m/s 超まで暴走し、自己位置ごと流れた。
        # 静止中 (/imu/is_still) の平均を取付の偏りとして引く。偏りが取れるまでは加速度を使わない
        if self.imu_still:
            self.acc_bias_n = min(self.acc_bias_n + 1, 200)
            k = 1.0 / self.acc_bias_n
            self.acc_bias_f += k * (sgn * fwd - self.acc_bias_f)
            self.acc_bias_l += k * (sgn * left - self.acc_bias_l)
        # /imu/is_still を出すのは実機の mpu9250_node だけ。来ていない構成 (sim) は従来どおり使う
        if self.still_seen and self.acc_bias_n < 50:
            return
        self.ax_imu = sgn * fwd - self.acc_bias_f
        self.ay_imu = sgn * left - self.acc_bias_l
        self.t_acc = self._now()
        if math.hypot(fwd, left) > self.reloc_shock:
            self._shock_until = self.t_acc + self.reloc_shock_hold
        if math.hypot(fwd, left) > self.reloc_hard_shock:
            self._hard_shock_until = self.t_acc + self.reloc_hard_hold

    def cb_ground_speed(self, msg: Float32):
        self.t_gs = self._now()
        self.ground_speed = float(msg.data)

    def cb_surface(self, msg: SurfaceState):
        # surface_estimator のスリップ率は参考値として使う (初期値の当て込み)
        if msg.slip_ratio > 0.0:
            self.slip = 0.7 * self.slip + 0.3 * float(msg.slip_ratio)

    def cb_range(self, msg: Range, name, angle):
        t = self._accept(msg.header)
        if t is None:
            return          # 古い測距はそのまま捨てる (格子に入れない)
        self.ranges[name] = (angle, float(msg.range), float(msg.max_range))
        if name == 'sonar':
            self.t_sonar = t
        else:
            self.t_tof = t

    def cb_scan(self, msg: LaserScan):
        t = self._accept(msg.header, self.max_age_scan)
        if t is None:
            return
        self.t_lidar = t
        self.scan = msg

    def cb_odom_init(self, msg: Odometry):
        if self._pose_init or self._now() < self._reinit_after:
            return
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw0 = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.ekf.yaw = yaw0
        self._pose_init = True
        self.get_logger().info(
            f"自己位置の初期値を /odom から取得: "
            f"({self.x:.2f}, {self.y:.2f}) yaw={math.degrees(yaw0):.1f}deg")

    def cb_lane(self, msg: LaneInfo):
        t = self._accept(msg.header, self.max_age_cam)
        if t is None:
            return
        self.t_cam = t
        self.lane = msg

    def cb_opp(self, msg: OpponentInfo):
        t = self._accept(msg.header, self.max_age_cam)
        if t is None:
            return
        self.t_opp = t
        self.opponent = msg

    # =================================================================
    def update(self):
        now = self._now()
        dt = 1.0 / self.rate
        self._w_used = True               # 次に届く車輪のメッセージから数え直す

        ok_imu = self._fresh(self.t_gyro)
        ok_wheel = self._fresh(self.t_wheel)
        ok_mag = self._fresh(self.t_mag) and self._mag_ok
        ok_tof = self._fresh(self.t_tof)
        ok_sonar = self._fresh(self.t_sonar)
        ok_lidar = self._fresh(self.t_lidar)
        ok_cam = self._fresh(self.t_cam) and self.lane is not None and self.lane.valid

        if self.stall_check or self.stall_flag:
            self._update_stall(now, ok_lidar)
            if self.stall_flag:
                self.pub_stalled.publish(Bool(data=bool(self.stalled or self.stalled_front)))
                self.pub_scene_moving.publish(Bool(data=bool(self.scene_moving)))
            if self.stall_check and self.stalled:
                self.wheel_speed = 0.0          # 次の車輪メッセージまで。止められているあいだは毎周期ここで 0 にする

        # --- 速度とスリップ ---
        # 観測器 (IMU・車輪・スキャンマッチ) は常に回し、カメラの対地速度はそれと整合するときだけ使う。
        # lane_detector の位相相関は速いと 1 フレームのずれが測れる範囲を超え、真の 1.4〜1.8 m/s で
        # ほぼ 0 を出した → 融合速度 0.1 m/s・滑り率 0.99 で停止した (2026-09-28、PC の検証)
        if self.use_accel_speed and self._fresh(self.t_acc):
            v_obs = self._observe_speed(dt, ok_wheel)
            gs_ok = (self._fresh(self.t_gs)
                     and abs(self.ground_speed - v_obs) < self.gs_max_diff
                     and (abs(v_obs) < 0.5 or self.ground_speed > self.gs_min_ratio * v_obs))
            self.gs_rejects += 0 if gs_ok or not self._fresh(self.t_gs) else 1
            if gs_ok:
                speed = 0.5 * v_obs + 0.5 * self.ground_speed
                self.slip = (max(0.0, min(0.9, 1.0 - speed / self.wheel_speed))
                             if self.wheel_speed > 0.3 else 0.0)
                self.speed = speed          # 観測器の状態もカメラ側へ寄せる
            else:
                speed = v_obs
        else:
            speed, self.slip = blend_speed(
                self.wheel_speed if ok_wheel else self.speed,
                self.ground_speed, self._fresh(self.t_gs), self.slip)
        if self.zero_wheel_stop > 0.0:
            if abs(self.wheel_speed) > 0.02:
                self._wheel_nonzero_t = now
            elif now - self._wheel_nonzero_t > self.zero_wheel_stop:
                speed = 0.0
        if self.obs_min_ratio > 0.0 and ok_wheel and self.wheel_speed > 0.3:
            speed = max(speed, self.obs_min_ratio * self.wheel_speed)
        if self.stall_flag and self.stall_freeze and self.stalled_front:
            speed = 0.0
        self.speed = speed

        # --- 位置 (融合ヨーによるデッドレコニング) ---
        yaw = self.ekf.yaw
        self.x += speed * math.cos(yaw) * dt
        self.y += speed * math.sin(yaw) * dt
        self.distance += abs(speed) * dt
        if self.pose_clamp and self.matcher is not None:
            f = self.matcher.f       # 距離場は外周の壁の外に 0.5 m の余白を持つ
            lo_x, lo_y = f.x_min + 0.5 + self.pose_clamp_inset, f.y_min + 0.5 + self.pose_clamp_inset
            hi_x = f.x_min + f.nx * f.res - 0.5 - self.pose_clamp_inset
            hi_y = f.y_min + f.ny * f.res - 0.5 - self.pose_clamp_inset
            cx, cy = min(hi_x, max(lo_x, self.x)), min(hi_y, max(lo_y, self.y))
            if (cx, cy) != (self.x, self.y):
                if now - self._clamp_warn_t > 2.0:
                    self._clamp_warn_t = now
                    self.get_logger().warn(f'位置の推定が外周の壁の外 ({self.x:.2f}, {self.y:.2f}) → 内側 ({cx:.2f}, {cy:.2f}) に留める')
                self.x, self.y = cx, cy

        # --- ローカル格子 ---
        self.grid.clear()
        n_sources = 0
        if ok_lidar and self.scan is not None:
            s = self.scan
            angles = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
            mx, my, myaw = self.lidar_mx, self.lidar_my, self.lidar_myaw
            if self.grid_comp:
                # 測った時の LiDAR の位置と向きを、今の車体座標で表す (点を 1 つずつ移すのと同じ)
                age = max(0.0, min(0.3, now - self.t_lidar)) + self.scan_latency
                da = (self.gyro - self.ekf.bias) * age
                ex = mx - self.speed * age * math.cos(0.5 * da)
                ey = my - self.speed * age * math.sin(0.5 * da)
                mx = ex * math.cos(da) + ey * math.sin(da)
                my = -ex * math.sin(da) + ey * math.cos(da)
                myaw -= da
            self.grid.add_scan(angles, np.asarray(s.ranges, float),
                               s.range_max, self.lidar_r,
                               _stride(self.lidar_free_step, s.angle_increment),
                               mx, my, myaw,
                               min_range=float(s.range_min),
                               hit_stride=_stride(self.lidar_hit_step, s.angle_increment))
            n_sources += 1
        if ok_tof:
            for name, (ang, dist, mx) in self.ranges.items():
                if name == 'sonar':
                    continue
                # ToF は 1 本ずつの点なので、壁の点が離れた小さな塊に見える。
                # 物体 (他車・落下物) の候補にはしない (障害物としては効く)
                self.grid.add_ray(ang, dist, mx, self.tof_r, prior=True)
            n_sources += 1
        if ok_sonar and 'sonar' in self.ranges:
            ang, dist, mx = self.ranges['sonar']
            # 超音波は指向性が甘い。±10度に広げて塗る (見落としより安全側)
            # 方向が確かでないので OCC_PRIOR (99) として置く (障害物としては効く)
            for a in (ang - 0.17, ang, ang + 0.17):
                self.grid.add_ray(a, dist, mx, self.sonar_r, prior=True)
            n_sources += 1
        # カメラのコリドーは「測距が届かない所を埋める」補助に留める。
        # LiDAR が生きているときは測距だけで走路が決まるので入れない
        # (通常走行は測距主体、という方針)。
        if (ok_cam and self.use_corridor and not ok_lidar
                and self.lane.corridor_width_m > 0.1):
            self.grid.add_corridor(0.5 * self.lane.corridor_width_m,
                                   self.lane.cross_track_error_m,
                                   self.lane.heading_error_rad,
                                   length=min(2.0, self.grid.x_max))
            n_sources += 1
        # 進入したくない路面の境界を仮想の壁として置く (自己位置が確かなときだけ)
        # 地図の壁の印 (障害物の候補から外す) は、進入回避領域が無くても付ける
        # (2026-10-11: use_keepout_areas false にすると壁の印まで止まる作りだった)
        pose_ok = (self.match_fit >= self.keepout_min_fit
                   and self.match_ok_run >= self.keepout_confirm
                   and not self._pose_doubtful(now))
        if pose_ok:
            if self.keepout_areas:
                self._add_keepouts()
            if self.map_wall_tol > 0 and self.matcher is not None:
                lat = 0.0 if self.grid_comp else self.scan_latency     # 点をずらしたなら今の姿勢で照らす
                yaw_s = self.ekf.yaw - (self.gyro - self.ekf.bias) * lat
                self.grid.mark_map_walls(self.matcher.f.lookup,
                                         self.x - self.speed * math.cos(yaw_s) * lat,
                                         self.y - self.speed * math.sin(yaw_s) * lat, yaw_s,
                                         self.map_wall_tol)
            if (self.onc is not None and ok_lidar and self.scan is not None and self.matcher is not None
                    and self.t_lidar != self._onc_t):
                self._find_oncoming(now)
        if (self.opponent is not None and self.opponent.stable_detected
                and self._fresh(self.t_opp)):
            ox = self.opponent.distance_m * math.cos(self.opponent.bearing_rad)
            oy = self.opponent.distance_m * math.sin(self.opponent.bearing_rad)
            self.grid.add_point(ox, oy, self.opp_r)
        self.grid.finish()

        # --- 地図スキャンマッチングで位置とヨーを締める ---
        if (self.use_match and self.matcher is not None and ok_lidar
                and self.scan is not None
                and (now - self._t_match) > self.match_period):
            self._t_match = now
            self._run_scan_match()
        if (self.use_match and self.matcher is not None and self.reloc_enable):
            self._apply_reloc()
            doubtful = self._pose_doubtful(now)
            # 速さを抑えるのは本当に疑わしいときだけ (不採用が続く・衝撃の直後・適合度 loc_doubt_fit 未満)。
            # 適合度 0.55〜0.70 は近くに止まった車が壁を隠すだけでも出て、⑤で 35 回も速さを抑えて遅くなった (✎ 2026-09-30)
            strong = (self.match_ng_run >= self.reloc_ng_run or now < self._shock_until
                      or self.match_fit < self.loc_doubt_fit)
            if strong != self._doubt_last or (now - self._t_doubt_pub) > 0.5:
                self._doubt_last = strong
                self._t_doubt_pub = now
                self.pub_doubt.publish(Bool(data=bool(strong)))
            if not doubtful:
                self._reloc_fail = 0
            if (ok_lidar and self.scan is not None and doubtful
                    and (now - self._t_reloc) > self.reloc_period):
                self._t_reloc = now
                n_global = (self.reloc_global_after_hard if now < self._hard_shock_until
                            else self.reloc_global_after)
                if self.reloc_global_after > 0 and self._reloc_fail >= n_global:
                    self._start_reloc(wide='global')
                else:
                    self._start_reloc(wide=(self._reloc_fail % 2 == 1))

        if self.conf is not None:
            self.pub_sure.publish(Bool(data=bool(ok_lidar and self.conf.sure(self.distance))))

        free_ahead = self.grid.free_ahead(0.0)
        clr_l, clr_r = self.grid.side_clearance()

        # --- 出力 ---
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = yaw_to_quat(yaw)
        odom.pose.covariance[35] = self.ekf.p00
        odom.twist.twist.linear.x = speed
        odom.twist.twist.angular.z = self.gyro - self.ekf.bias
        self.pub_odom.publish(odom)
        self.pub_dist.publish(Float64(data=float(self.distance)))
        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(t)

        st = FusionState()
        st.header.stamp = stamp
        st.header.frame_id = 'base_link'
        st.yaw_rad = float(yaw)
        st.yaw_rate_radps = float(self.gyro - self.ekf.bias)
        st.gyro_bias_radps = float(self.ekf.bias)
        st.speed_mps = float(speed)
        st.slip_ratio = float(self.slip)
        st.yaw_sigma_rad = float(self.ekf.yaw_sigma)
        st.free_ahead_m = float(free_ahead)
        st.clearance_left_m = float(clr_l)
        st.clearance_right_m = float(clr_r)
        st.corridor_width_m = float(
            self.lane.corridor_width_m if ok_cam else (clr_l + clr_r))
        st.ok_wheel = ok_wheel
        st.ok_imu = ok_imu
        st.ok_mag = ok_mag
        st.ok_tof = ok_tof
        st.ok_sonar = ok_sonar
        st.ok_lidar = ok_lidar
        st.ok_camera = ok_cam
        st.range_sources = int(n_sources)

        # --- データ鮮度を 1 つの指標にまとめる ---
        # 「何本のセンサが」「どれくらい新しい情報を」出しているかで決める。
        # 下流 (経路計画) はこれを速度に掛ける。センサが薄いときや更新が
        # 遅れているときに、見えていないまま飛ばさないようにするため。
        ages = [now - t for t in (self.t_lidar, self.t_tof, self.t_sonar)
                if t > 0.0 and self._fresh(t)]
        worst = max(ages) if ages else self.timeout
        fresh_f = max(0.5, min(1.0, 1.0 - max(0.0, worst - self.age_grace)
                                / max(1e-3, self.timeout - self.age_grace)))
        # LiDAR が生きていれば前方は全部見えているので、ToF・超音波が無くても速さは落とさない。
        # ✎ 2026-10-06: 超音波・ToF を外した 3 台戦 20 本 (valR) で、LiDAR だけ = 1 種類 → 0.75 倍になり
        # 平均の速さが 25% 落ちて得点 17.5 → 15.7 (実機で超音波・ToF が途切れるだけで同じことが起きる)
        src_f = 1.0 if ok_lidar else {0: 0.0, 1: 0.75}.get(n_sources, 1.0)
        pose_f = 1.0 if ok_imu else 0.7
        st.worst_age_s = float(worst)
        st.data_health = float(max(0.0, min(1.0, fresh_f * src_f * pose_f)))
        st.n_dropped = int(self.n_dropped)
        self.pub_state.publish(st)

        if self.pub_grid_on:
            self.publish_grid(stamp)

    # -----------------------------------------------------------------
    def _find_oncoming(self, now):
        """向かってくる車を、新しいスキャンごとに 1 回探して /fusion/oncoming に出す。"""
        s = self.scan
        self._onc_t = self.t_lidar
        age = max(0.0, min(0.3, now - self.t_lidar)) + self.scan_latency      # 測った時の車の位置と向きで地図に置く
        wz = self.gyro - self.ekf.bias
        yaw = self.ekf.yaw - wz * age
        x = self.x - self.speed * math.cos(yaw + 0.5 * wz * age) * age
        y = self.y - self.speed * math.sin(yaw + 0.5 * wz * age) * age
        k = max(1, _stride(math.radians(0.5), s.angle_increment))
        r = np.asarray(s.ranges, float)[::k]
        a = yaw + self.lidar_myaw + s.angle_min + np.arange(r.size) * k * s.angle_increment
        c, n = math.cos(yaw), math.sin(yaw)
        hit = self.onc.on_scan(self.t_lidar - self.scan_latency, a, r,
                               (x + c * self.lidar_mx - n * self.lidar_my, y + n * self.lidar_mx + c * self.lidar_my),
                               self.matcher.f.lookup, yaw)
        if hit is not None:
            b = float(wrap_pi(hit[2] - self.ekf.yaw))
            self.pub_onc.publish(Float32MultiArray(data=[float(hit[0]), float(hit[1]), b]))

    def _add_keepouts(self):
        """
        地図上の「入りたくない領域」の境界を、車体座標に直して格子へ置く。

        面ごと塗り潰すのではなく **境界線だけ** を置く。塗り潰すと領域の
        向こう側へ抜ける経路まで消えてしまい、いざ入ってしまったときに
        出られなくなる。
        """
        c, s = math.cos(-self.ekf.yaw), math.sin(-self.ekf.yaw)
        step = max(self.grid.res, 0.05)
        for name, x0, y0, x1, y1 in self.keepout_areas:
            pts = []
            nx = max(2, int((x1 - x0) / step))
            ny = max(2, int((y1 - y0) / step))
            for i in range(nx + 1):
                x = x0 + (x1 - x0) * i / nx
                pts.append((x, y0))
                pts.append((x, y1))
            for j in range(ny + 1):
                y = y0 + (y1 - y0) * j / ny
                pts.append((x0, y))
                pts.append((x1, y))
            for gx, gy in pts:
                dx, dy = gx - self.x, gy - self.y
                if abs(dx) > 4.0 or abs(dy) > 4.0:
                    continue
                lx = dx * c - dy * s
                ly = dx * s + dy * c
                if self.grid.in_bounds(lx, ly):
                    self.grid.add_point(lx, ly, 0.02, prior=True)

    def _observe_speed(self, dt, ok_wheel):
        """カメラの対地速度が無いときの速度: IMU で予測し、車輪速で補正する。

        車輪速が予測から大きく離れたら (空転・滑走)、ほとんど信じない。
        スリップ率は車輪速との比で出す (トラクション制御の入力になる)。
        """
        # 衝突の衝撃 (壁で 100 m/s² 級) をそのまま積むと速度が -5 m/s に飛んだ。
        # タイヤが出せる加速度 (≈ μg) を超える分は車の加減速ではないので頭打ちにする
        ax = max(-8.0, min(8.0, self.ax_imu))
        v = self.speed + ax * dt
        w = self.wheel_speed
        if ok_wheel:
            gate = self.obs_gate + 0.15 * abs(v)
            self.obs_spin = abs(w - v) > gate
            self._spin_t = self._spin_t + dt if self.obs_spin else 0.0
            if self.obs_spin and self.obs_spin_max > 0.0 and self._spin_t > self.obs_spin_max:
                self.obs_spin = False      # 長く続く食い違いは空転ではなく推定のずれ → 見積もりへ戻す
            k = self.obs_k_slip if self.obs_spin else self.obs_k
            v += k * (w - v)
        # 旋回中の補正。ヘアピンで空転中に前後加速度だけを積むと、横滑りの見かけの前後加速度で
        # 推定が 2.8 → 7 m/s まで暴走し、自己位置ごと外れた (2026-09-28)
        r = self.gyro
        if abs(r) > self.obs_turn_rate and self._fresh(self.t_acc):
            v_turn = self.ay_imu / r
            if 0.0 < v_turn < 7.0:
                v += self.obs_k_turn * (v_turn - v)
        if abs(w) < 0.02 and abs(v) < 0.3:
            v *= 0.8                                   # 車輪が止まっていて遅ければ止まっている
        v = max(-2.0, min(7.0, v))
        if w > 0.3:
            self.slip = max(0.0, min(0.9, 1.0 - v / w))
        else:
            self.slip = 0.0
        return v

    def _along_search(self, pose, pts, cost0):
        """照合した姿勢を進行方向へ ±as_range ずらしたコストの谷。はっきりした一意の谷がずれた所にあれば、そのずれ [m] を返す。"""
        ks = np.arange(-self.as_range, self.as_range + 1e-6, self.as_step)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        cs = np.array([self.matcher.cost((pose[0] + k * c, pose[1] + k * s, pose[2]), pts) for k in ks])
        i = int(np.argmin(cs))
        k = float(ks[i])
        if abs(k) < self.as_min or not cs[i] < self.as_ratio * cost0:
            return None
        far = np.abs(ks - k) >= self.as_excl
        if far.any() and not cs[i] < self.as_ratio2 * float(cs[far].min()):
            return None
        return k

    def _run_scan_match(self):
        """
        推測航法の姿勢を初期値に、LiDAR を壁地図へ合わせて補正する。

        採用条件を厳しめにしてあるのは、合わない姿勢に飛ぶと
        参照ラインごと壊れるため。適合度が低い / 補正量が大きすぎる
        ものは捨て、採用時も alpha で徐々に寄せる。
        """
        s = self.scan
        angles = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
        rng_m = np.asarray(s.ranges, float)
        if self.match_front_far > 0.0:
            rng_m = np.where((np.abs(wrap_pi_arr(angles + self.lidar_myaw)) < self.match_front_cone) & (rng_m > self.match_front_far),
                             np.inf, rng_m)
        pts = scan_to_points(angles, rng_m,
                             s.range_max, min_range=max(0.05, s.range_min),
                             stride=_stride(self.match_step, s.angle_increment),
                             origin_x=self.lidar_mx, origin_y=self.lidar_my,
                             mount_yaw=self.lidar_myaw)
        age = 0.0
        if self.match_motion_comp:
            age = max(0.0, min(0.2, self._now() - self.t_lidar)) + self.scan_latency
        wz = self.gyro - self.ekf.bias
        yaw_m = self.ekf.yaw - 0.5 * wz * age
        pose0 = (self.x - self.speed * math.cos(yaw_m) * age, self.y - self.speed * math.sin(yaw_m) * age,
                 wrap_pi(self.ekf.yaw - wz * age))
        if self.match_drop_beyond > 0.0:
            pts = self.matcher.drop_beyond(pose0, pts, self.match_drop_beyond)
        pose, cost, fit = self.matcher.search(pose0, pts)
        k_as = None
        if self.as_range > 0.0:
            k = self._along_search(pose, pts, cost)
            k_as = k
            if k is not None:
                pose = (pose[0] + k * math.cos(pose[2]), pose[1] + k * math.sin(pose[2]), pose[2])
                cost = self.matcher.cost(pose, pts)
                fit = max(0.0, 1.0 - math.sqrt(cost) / self.matcher.max_corr)
                self.n_along_search += 1
        fit0 = fit
        if fit < self.match_min_fit and self.match_min_inlier > 0.0:
            inl = self.matcher.inlier_ratio(pose, pts, self.match_inlier_tol)
            if inl >= self.match_min_inlier:
                fit = max(fit, min(inl, self.match_min_fit + 0.01))   # 採るが、適合度としては下限ぎりぎり (疑いの判定は緩めない)
        self.match_fit = float(fit)
        dx, dy = pose[0] - pose0[0], pose[1] - pose0[1]
        lat_only = False
        ag = self.matcher.along_gain(pose, pts, cost) if (self.match_along_min_gain > 0.0 or self._match_log is not None or self.conf is not None) else 0.0
        if self.conf is not None:
            self.conf.on_match(fit0, ag, math.hypot(dx, dy), self.distance)
            if self.conf.view_bad > 0.0:
                c, sn = math.cos(pose0[2]), math.sin(pose0[2])      # 直す前の位置から見た景色で比べる
                self.conf.on_view(*view_mismatch(self._walls_arr, pose0[0] + c * self.lidar_mx - sn * self.lidar_my,
                                                 pose0[1] + sn * self.lidar_mx + c * self.lidar_my, pose0[2],
                                                 angles + self.lidar_myaw, s.ranges, self.view_tol))
        if (self.match_along_min_gain > 0.0 and fit >= self.match_min_fit
                and ag < self.match_along_min_gain):
            # 前後は決まらない: 横方向の成分だけ残す
            lat_only = True
            nx, ny = -math.sin(pose[2]), math.cos(pose[2])
            dl = dx * nx + dy * ny
            dx, dy = dl * nx, dl * ny
        if self._match_log is not None:
            self._match_log.write(f'{self._now():.3f} {pose0[0]:.3f} {pose0[1]:.3f} {pose0[2]:.4f} {fit0:.3f} {fit:.3f} '
                                  f'{pose[0] - pose0[0]:.3f} {pose[1] - pose0[1]:.3f} {wrap_pi(pose[2] - pose0[2]):.4f} '
                                  f'{int(lat_only)} {self.speed:.2f} {age:.3f} {ag:.5f}\n')
        max_corr = self.match_max_corr if k_as is None else self.match_max_corr + abs(k_as)
        if fit < self.match_min_fit or math.hypot(dx, dy) > max_corr:
            self.n_match_ng += 1
            self.match_ng_run += 1
            self.match_ok_run = 0
            # 前後が大きくずれると正面の点が合わず照合ごと落ちる。そのときも正面の壁で前後を見る (向きは前回までの照合の値)
            if self.fa_gain > 0.0 and self._walls_arr is not None and self.match_ng_run <= 10:
                self._front_along(angles, np.asarray(s.ranges, float), age)
            return
        self.match_ng_run = 0
        self.match_ok_run += 1
        self._dist_good = self.distance
        if not lat_only:
            self._dist_full = self.distance
        a = self.match_alpha
        self.x += a * dx
        self.y += a * dy
        if not lat_only and k_as is None:      # 前後の広い探索で大きく直したときは速度に返さない
            # 進行方向に前 (後) へ直した = 推測航法の速度が遅 (速) かった
            along = dx * math.cos(pose0[2]) + dy * math.sin(pose0[2])
            self._learn_wheel_scale(a * along)
            corr = self.obs_k_match * along / max(1e-3, self.match_period)
            self.speed += max(-0.5, min(0.5, corr))
        dyaw = wrap_pi(pose[2] - pose0[2])
        self.ekf.yaw = wrap_pi(self.ekf.yaw + a * dyaw)
        self.n_match_ok += 1
        if self.fa_gain > 0.0 and self._walls_arr is not None:
            self._front_along(angles, np.asarray(s.ranges, float), age)

    def _ray_wall(self, px, py, th):
        """地図の壁への光線の距離と、当たった壁の単位法線。当たらなければ (inf, None)。"""
        W = self._walls_arr; dx, dy = math.cos(th), math.sin(th)
        a = W[:, :2]; b = W[:, 2:] - a
        den = dx * b[:, 1] - dy * b[:, 0]; ok = np.abs(den) > 1e-9; den = np.where(ok, den, 1.0)
        qx = a[:, 0] - px; qy = a[:, 1] - py
        t = (qx * b[:, 1] - qy * b[:, 0]) / den; u = (qx * dy - qy * dx) / den
        v = ok & (t > 0) & (u >= 0) & (u <= 1)
        if not v.any():
            return math.inf, None
        i = int(np.argmin(np.where(v, t, np.inf))); L = math.hypot(b[i, 0], b[i, 1])
        return float(t[i]), (-b[i, 1] / L, b[i, 0] / L)

    def _front_along(self, angles, rng, age):
        """正面の壁の実測と地図の予測の食い違いで前後を直す (front_along_gain)。"""
        yaw = self.ekf.yaw
        px = self.x - self.speed * math.cos(yaw) * age; py = self.y - self.speed * math.sin(yaw) * age
        c, s_ = math.cos(yaw), math.sin(yaw)
        ox = px + c * self.lidar_mx - s_ * self.lidar_my; oy = py + s_ * self.lidar_mx + c * self.lidar_my
        inc = angles[1] - angles[0] if len(angles) > 1 else 1.0
        D = []
        for k in np.linspace(-self.fa_cone, self.fa_cone, self.fa_rays):
            j = int(round((k - self.lidar_myaw - angles[0]) / inc))
            if j < 1 or j >= len(rng) - 1:
                return
            m = rng[j - 1:j + 2]; m = m[np.isfinite(m) & (m > 0.05)]
            if len(m) == 0:
                return
            meas = float(np.median(m))
            pred, n = self._ray_wall(ox, oy, yaw + k)
            if n is None or not (self.fa_min <= meas <= self.fa_max_rng and self.fa_min <= pred <= self.fa_max_rng):
                return
            if abs(n[0] * c + n[1] * s_) < self.fa_incid:
                return
            D.append(pred - meas)
        D = np.asarray(D); d = float(np.median(D))
        if float(np.max(np.abs(D - d))) > self.fa_spread or abs(d) > self.fa_max:
            self.fa_prev = None
            return
        if abs(d) < 0.03:
            self.fa_prev = None
            return
        prev = self.fa_prev
        self.fa_prev = d
        if prev is None or abs(d - prev) > 0.2 or d * prev <= 0:
            return            # 1 回だけの食い違い (地図に無い物など) は採らない。次に同じ差が出たら採る
        g = self.fa_gain * d
        self.x += g * c; self.y += g * s_
        self._learn_wheel_scale(g)
        self.fa_prev = d - g
        self.n_front_along += 1
        if abs(d) > 0.3:
            self.get_logger().info(f'正面の壁で前後を直す: 差 {d:+.2f} m → {g:+.2f} m ({self.x:.2f},{self.y:.2f})',
                                   throttle_duration_sec=0.5)

    # -----------------------------------------------------------------
    def _pose_doubtful(self, now):
        """自己位置が疑わしいか (再位置決めを回す・仮想の壁を置かない)。"""
        return (self.match_ng_run >= self.reloc_ng_run
                or self.match_fit < self.reloc_doubt_fit
                or now < self._shock_until)

    def _start_reloc(self, wide=False):
        """広域探索を別スレッドで始める (Jetson で 100 ms 級なので制御周期を止めない)。
        wide は向きの大きなずれ用 (向き ±reloc_wide_yaw_range_rad・位置 ±reloc_wide_radius_m)。"""
        with self._reloc_lock:
            if self._reloc_busy:
                return
            self._reloc_busy = True
        s = self.scan
        angles = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
        kw = dict(min_range=max(0.05, s.range_min), origin_x=self.lidar_mx,
                  origin_y=self.lidar_my, mount_yaw=self.lidar_myaw)
        rng = np.asarray(s.ranges, float)
        # 間引きは角度で (sim 0.5度で stride 8/4 だったのと同じ 4度/2度)。点数で書くと
        # 実機 UST-20LX-H01 (0.125度) では 4 倍の点になり、探索も 4 倍遅くなる
        inc = s.angle_increment
        pts = scan_to_points(angles, rng, s.range_max,
                             stride=_stride(math.radians(4.0), inc), **kw)
        pts_fine = scan_to_points(angles, rng, s.range_max,
                                  stride=_stride(math.radians(2.0), inc), **kw)
        pose0 = (self.x, self.y, self.ekf.yaw)
        epoch = getattr(self, '_reloc_epoch', 0)

        def work():
            try:
                if wide == 'global':
                    f = self.matcher.f
                    cx = f.x_min + 0.5 * f.nx * f.res
                    cy = f.y_min + 0.5 * f.ny * f.res
                    cands = self.matcher.search_wide(
                        (cx, cy, pose0[2]), pts, pts_fine,
                        radius_m=0.5 * max(f.nx, f.ny) * f.res, yaw_range=self.reloc_yaw_range,
                        topk=12, n_refine=30)    # 候補を多めに残す: 駐車枠 (1.24 m おき) のように似た位置が並ぶ所で、
                                                 # 真の位置を落として 1 枠ずれた所を「一意」と取った (ocs、✎ 2026-10-03)
                else:
                    cands = self.matcher.search_wide(
                        pose0, pts, pts_fine,
                        radius_m=self.reloc_wide_radius if wide else self.reloc_radius,
                        yaw_range=self.reloc_wide_yaw if wide else self.reloc_yaw_range)
            except Exception as e:      # noqa: BLE001
                self.get_logger().error(f"再位置決めで例外: {e}")
                cands = []
            with self._reloc_lock:
                # 探索のあいだに /odom/reset で姿勢を置き直していたら、古い起点からの差分は捨てる
                # (2026-10-12 実機: 発進 0.02 秒後に待機中の探索の結果が当たり、スタート位置から 1.72 m 飛んだ)
                if getattr(self, '_reloc_epoch', 0) == epoch:
                    self._reloc_result = (pose0, cands, wide)
                self._reloc_busy = False
        threading.Thread(target=work, daemon=True).start()

    def _apply_reloc(self):
        """
        広域探索の結果を採否判定して当てる。探索中に車が動いた分は、
        探索の起点 (pose0) からの差分として今の姿勢に足す。
        """
        with self._reloc_lock:
            res, self._reloc_result = self._reloc_result, None
        if res is None:
            return
        pose0, cands, wide = res
        if not cands:
            self._reloc_fail += 1
            return
        (bx, by, bth), _, bfit = cands[0]
        fit2 = cands[1][2] if len(cands) > 1 else 0.0
        dx, dy = bx - pose0[0], by - pose0[1]
        jump = math.hypot(dx, dy)
        dyaw = wrap_pi(bth - pose0[2])
        min_fit = (self.reloc_global_min_fit if wide == 'global'
                   else self.reloc_wide_min_fit if wide else self.reloc_min_fit)
        if bfit < min_fit or bfit - fit2 < self.reloc_margin:
            self._reloc_fail += 1
            return                      # 合わない / 曖昧 (平行な壁の通路など)
        if jump < self.reloc_min_jump and abs(dyaw) < self.reloc_min_dyaw:
            self._reloc_fail = 0
            return                      # 今の推定で合っている
        if self.reloc_jump_base > 0.0 and self._now() >= self._shock_until and self.distance > 0.5:   # 置いた直後 (走る前) は大きく直せる
            allow = self.reloc_jump_base + self.reloc_jump_per * max(0.0, self.distance - self._dist_good)
            if self.reloc_jump_along_per > 0.0:
                # 前後 (今の向き) と横に分ける。横は側壁でよく決まるので従来の制限、前後は前後まで決まった照合からの距離で
                c0, s0 = math.cos(pose0[2]), math.sin(pose0[2])
                j_al = abs(dx * c0 + dy * s0); j_lat = abs(-dx * s0 + dy * c0)
                allow_al = self.reloc_jump_base + self.reloc_jump_along_per * max(0.0, self.distance - self._dist_full)
                bad = j_lat > allow or j_al > max(allow, allow_al)
                why = (f"横 {j_lat:.2f} m (許す {allow:.2f})・前後 {j_al:.2f} m (許す {max(allow, allow_al):.2f}、"
                       f"前後が決まってから {self.distance - self._dist_full:.1f} m)")
            else:
                bad = jump > allow
                why = f"{jump:.2f} m の飛びは、照合が当たってから {self.distance - self._dist_good:.1f} m で起こりうるずれ {allow:.2f} m を超える"
            if bad:
                self._reloc_fail += 1
                self.get_logger().warn(f"再位置決めを捨てた: {why} (適合度 {bfit:.2f}・2 番目 {fit2:.2f})")
                return
        self._reloc_fail = 0
        self.get_logger().warn(
            f"再位置決め{' (全域)' if wide == 'global' else ' (向きを広げて)' if wide else ''}: ({self.x:.2f},{self.y:.2f}) → "
            f"({self.x + dx:.2f},{self.y + dy:.2f}) "
            f"ずれ {jump:.2f} m / {math.degrees(dyaw):+.0f} 度、適合度 {bfit:.2f} (2 番目 {fit2:.2f})")
        self.x += dx
        self.y += dy
        self.ekf.yaw = wrap_pi(self.ekf.yaw + dyaw)
        if self.conf is not None:
            self.conf.lose()            # 飛んだ先が正しいかは、次の照合で確かめる
        if self.onc is not None:
            self.onc.reset()
        self.pub_reloc_jump.publish(Float32MultiArray(data=[float(jump), float(dyaw)]))
        self.match_fit = bfit
        self.match_ng_run = 0
        self.match_ok_run = 0           # 仮想の壁は通常のマッチで確かめ直してから
        self.n_reloc += 1

    def publish_grid(self, stamp):
        g = OccupancyGrid()
        g.header.stamp = stamp
        g.header.frame_id = 'base_link'
        g.info.resolution = self.grid.res
        g.info.width = self.grid.nx      # x 方向 (格子は転置して並べる)
        g.info.height = self.grid.ny
        g.info.origin.position.x = self.grid.x_min
        g.info.origin.position.y = self.grid.y_min
        g.info.origin.orientation.w = 1.0
        g.data = self.grid.to_int8().tolist()
        self.pub_map.publish(g)


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
