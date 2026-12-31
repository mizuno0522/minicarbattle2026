#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
走行指令の調停 (アービタ)。全コントローラの出力はここを必ず通る。

責務:
  1. /drive_cmd を購読し、期限内で最も優先度の高い指令を選ぶ
  2. 目標速度 [m/s] を ESC スロットル [-1,1] へ変換 (フィードフォワード + PI)
     → カーペット / 人工芝 / 低μ路で速度が揃い、BT の想定どおりに動く
  3. トラクション制御: スリップ検出時にスロットルを絞る (④低μ路)
  4. スルーレート制限: 急なステア/スロットル変化を抑え、荷重移動による
     スピンとギヤトレインへの衝撃を減らす
  5. 前方距離による速度上限 (衝突を減らして手動復帰ペナルティ⑨を避ける)
  6. /run が false、または指令途絶で中立へ落とす

出力: /actuator_cmd (minicar_msgs/DriveCommand, use_raw_throttle=true)
"""

import collections
import math
import time

import numpy as np

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from minicar_common import live_params
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import Bool, Float32, Int8, String
from sensor_msgs.msg import LaserScan, Range

from minicar_msgs.msg import (DriveCommand, SurfaceState, VehicleStatus,
                              OpponentInfo, FusionState)


class CmdArbiter(Node):

    def __init__(self):
        super().__init__('cmd_arbiter')

        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('cmd_timeout_s', 0.4)

        # --- 速度制御 ---
        self.declare_parameter('speed_kp', 0.35)
        # 減速側 (目標 < 実速度) の P ゲイン。負値で speed_kp と同じ (従来どおり)。
        # FF (目標×ff_gain) が大きく P が弱いと、計画した制動がスロットルに出ず
        # ヘアピン入口でふくらむ (sim 2026-09-26: 計画 6 m/s² に対し 1〜2 m/s²)。
        self.declare_parameter('speed_kp_brake', -1.0)
        # 減速側 P ゲインを効かせるのは、誤差がこの不感帯 [m/s] を超えたぶんだけ (0 で従来の掛け方)。
        # MPPI の指令は ±0.1 m/s 揺れるので、不感帯なしだと直線でも細かく減速して遅くなる。
        self.declare_parameter('speed_brake_deadband', 0.0)
        # ✎ 2026-11-07 夜 (なぜ 5 回): 目標の下がり方 (減速) の見込み。目標が惰行の減速 (c0 + c1·v) より速く下がっている間は
        #   スロットルを 0 以下にしてブレーキ (coast_brake) を出す。前は目標の速さの見込みしか無く、目標が 2.1 m/s² で下がっても
        #   スロットルが 82% 正のままで実の減速は 0.17 m/s²、角で目標より最大 0.96 m/s 速く入っていた (sim 段 3)。
        #   惰行の式は実機 10/12 の録画から出した車の式 (wheel_speed_model の esc: 0.6 + 0.2 v)
        self.declare_parameter('decel_ff', False)
        self.declare_parameter('decel_ff_coast_c0', 0.6)
        self.declare_parameter('decel_ff_coast_c1', 0.2)
        self.declare_parameter('decel_ff_margin_mps2', 0.2)
        self.declare_parameter('decel_ff_tau_s', 0.1)          # 目標の微分の平滑
        # 誤差が不感帯を超えて負 (減速したい) のとき、積分項の正の溜まりを捨てる。
        # 最高速に張り付く直線で積分が上限まで巻き上がり、ヘアピン手前でスロットルが
        # 1.0 から下がらず制動が遅れていた (sim 2026-09-26)。false で従来どおり。
        self.declare_parameter('speed_i_reset_on_brake', False)
        self.declare_parameter('speed_ki', 0.55)
        self.declare_parameter('speed_i_limit', 0.35)
        # 停止指令 (目標 0) のとき、まだ前へ走っていればブレーキを掛ける [スロットル/(m/s)]。0 = 掛けない (従来どおり中立)。
        # 実機 2026-10-11: 2.8 m/s で目標 0 になっても中立の惰行 (約 1 m/s^2) のままで、角を曲がりきれず壁に当たった
        self.declare_parameter('stop_brake_gain', 0.0)
        self.declare_parameter('stop_brake_min_speed_mps', 0.4)
        # ニュートラルブレーキ (ESC に設定が無いのでここで作る)。前進中に駆動が要らなくなったら (スロットル <= 0)
        # 中立で流さず、少なくともこの強さのブレーキをかける。0 で無効。stop_brake_min_speed_mps より遅いときはかけない
        self.declare_parameter('coast_brake', 0.0)
        # 負のスロットルを続けてよい時間。FW は回転センサなしで 1.2 秒続くと後退の駆動へ切り替えるので、
        # その前に 0.15 秒だけ中立を挟んでやり直す (前進の指令のときだけ)
        self.declare_parameter('brake_hold_max_s', 1.0)
        # /run が false になった (周回の終わり・監視の停止) ときのブレーキの強さ。0 で無効 (中立へ戻すだけ)。
        # 2026-10-12 実機: 中立の惰行で 2.3 m 以上流れて壁に当たった。走っていれば brake_hold_max_s までブレーキをかける
        self.declare_parameter('halt_brake', 0.0)
        # 止まった所からの動き出し。目標速度があるのに実速度がほぼ 0 のまま 0.2 秒を超えたら、スロットルをこの率 [1/s] で
        # 足していく (上乗せは breakaway_max まで)。0 で無効。2026-10-12 実機: 角で全開ブレーキ → 完全停止の後、
        # 目標 0.3〜0.4 m/s の見込みスロットル +0.10 では舵を切った状態 (芝・カーペットとも) から動き出せず、そのまま止まり続けた
        # 目標速度の上がり方の上限 [m/s2]。0 で無効 (目標が跳べばスロットルも跳ぶ)。角の出口で目標が 1.3 → 3.4 m/s に跳び、
        # 舵がまだ残っているうちに全開になって直線の入口でふらつく (2026-10-12 実機、ユーザー指摘「直線の加速が急すぎる？」)。
        # 下げる向き (減速) は制限しない
        self.declare_parameter('accel_limit_mps2', 0.0)
        self.declare_parameter('breakaway_ramp_per_s', 0.0)
        self.declare_parameter('breakaway_max', 0.15)
        self.declare_parameter('throttle_ff_gain', 0.45)   # throttle = speed * gain
        # 前進の見込みのスロットル = offset + speed * gain (✎ 2026-10-11)。実機の ESC は v = g * (thr - off) なので
        # gain = 1/g、offset = off にすると見込みだけで目標の速度になる (tools/calib/throttle_speed_lidar.py の結果)。
        # 既定の 0.45・0 は実機の式 (10 * (thr - 0.075)) に対して 0.4 m/s の目標で 1.05 m/s ぶんのスロットルを出す
        self.declare_parameter('throttle_ff_offset', 0.0)
        # 後退側の切片。実機の ESC (TBLE-04SR) は後退が弱く、-0.26〜-0.30 では床で動き出さないことがある
        self.declare_parameter('throttle_ff_offset_reverse', 0.0)
        self.declare_parameter('min_throttle_to_move', 0.10)
        self.declare_parameter('max_throttle', 0.85)
        self.declare_parameter('max_reverse_throttle', 0.35)
        # 前進中のブレーキの上限 (0 なら max_reverse_throttle と同じ)。後退の上限とは別に持つ
        self.declare_parameter('max_brake_throttle', 0.0)
        # 後退を指令してからこの秒数は、速度の帰還を min(融合の速度, 車輪速) にする (0 で無効)。
        # ✎ 2026-10-29 実機: 後退から停止へ移る減速を IMU が積み、融合の速度が実際は 0 なのに +1.3 m/s まで行き過ぎて、
        # 脱出の後の前進で全制動 (-1.0) → 止まって再びスタック判定、をくり返した。後退の直後だけなのでレース中の減速は変えない
        self.declare_parameter('reverse_settle_s', 0.0)
        # 速度の帰還 (融合の速度) が疑わしい間は、スロットルを見込み (目標の速さに要るぶん) より上げない・積分を増やさない・
        # 動き出しの上乗せをしない。疑わしい = 前進中 (見積もりの車輪速も前) なのに融合の速度が -fb_guard_neg_mps を下回った
        # (と fb_guard_on_loc_doubt なら /fusion/loc_doubt が立った)。その時からこの秒数続ける (0 で無効)。
        # ✎ 2026-10-29 実機 (v_max 0.4): 融合の位置が後ろへ 0.2 m 飛ぶと融合の速度が -0.3〜-0.7 m/s と出て、PI と動き出しの
        # 上乗せがスロットルを 0.10 → 0.18〜0.22 (ESC で 0.9〜1.1 m/s) へ上げ、積分が残って 2 秒ほど続いた。でこぼこ道の
        # 区間でこれが起き、約 1.1 m/s で反対側の壁に正面から当たった
        self.declare_parameter('fb_guard_hold_s', 0.0)
        self.declare_parameter('fb_guard_neg_mps', 0.1)
        # /fusion/loc_doubt でも疑う。10/12 の速い周では適合度の低さで数十秒立ち続けていた (そのまま使うと 3〜7% 遅い) ので既定は使わない
        self.declare_parameter('fb_guard_on_loc_doubt', False)

        # --- スルーレート ---
        self.declare_parameter('steer_slew_per_s', 6.0)     # [1/s]
        self.declare_parameter('throttle_slew_per_s', 3.0)
        self.declare_parameter('brake_slew_per_s', 12.0)    # 減速方向は速く

        # --- トラクション制御 ---
        self.declare_parameter('traction_control', True)
        self.declare_parameter('tc_slip_target', 0.12)
        self.declare_parameter('tc_gain', 1.2)
        self.declare_parameter('tc_min_factor', 0.35)

        # --- 前方距離による速度上限 ---
        self.declare_parameter('front_speed_limit', True)
        self.declare_parameter('front_stop_distance_m', 0.18)
        self.declare_parameter('front_slow_distance_m', 0.60)
        self.declare_parameter('front_min_speed_mps', 0.25)
        # 前方距離の制限を免除するコントローラ。
        # 脱出中(recovery)は「壁に触れた状態から出る」のが仕事なので、
        # 前方が近いことを理由に速度 0 に絞ると永久に出られなくなる
        # (実測: 前が壁・後ろも塞がりで recovery が空回りし続けた)。
        self.declare_parameter('front_limit_exempt_sources', ['recovery', 'turnaround'])
        # 前方距離は超音波と LiDAR (/scan) の近い方。LiDAR は車幅の帯 (|y| < front_lidar_half_width_m) の中で
        # いちばん近い点の前後距離。どちらもこの秒数より古ければ使わない。
        # ✎ 2026-10-29: 10/10 に超音波を撤去してから前方の制限は 1 度も効いていなかった (/sensors/sonar_front は
        # 無発行で front_dist が inf のまま)。でこぼこ道の裏の壁に MPPI のまま何度も正面から当たった (IMU 20 m/s^2)。
        # 10/12 の 6 本の録画で帯の前方最小は 0.09〜0.47 m (0.6 m 未満で減速する所はあるが当たる手前で止まらない)
        self.declare_parameter('front_lidar', True)
        self.declare_parameter('front_lidar_half_width_m', 0.12)
        # ✎ 2026-12-27: LiDAR の前方距離から、測ってから車が進んだぶん (速さ × 経った時間) を引く。A1M8 は次のスキャンまで
        #   0.14 s 空くので、引かないと 2 m/s で最大 0.29 m 遠く見積もる (UST は 0.025 s)
        self.declare_parameter('front_lidar_age_comp', True)
        # ✎ 2026-12-27: 進んだぶんだけでなく、曲がったぶんも直す (front_arc のとき)。スキャンの点を、測った時刻から今までの動き
        #   (速さとジャイロ) で今の車から見た位置へ移し、弧の距離を引き直す。前は向きの変化を無視していて、A1M8 (0.14 s 間隔) の
        #   sim 3 m/s では南東の角でだけ強制ブレーキが立っていた (8 回すべて同じ角)。false で従来の「進んだ距離を引く」
        self.declare_parameter('front_lidar_ego_comp', True)
        self.declare_parameter('front_lidar_ego_period_s', 0.04)  # 引き直しの間隔
        self.declare_parameter('front_lidar_min_range_m', 0.03)   # これより近い点は自車 (L 字の板・ケーブル)
        self.declare_parameter('front_sensor_timeout_s', 0.3)
        # 前方の距離を「今の舵で進む弧」に沿って測り、止まれる速度 v (v*遅れ + v^2/(2*減速度) = 距離 - 停止距離) で上限をかける。
        # ✎ 2026-10-29 夜: 真っすぐの帯 (幅 0.24 m) と 0.6 m からの線形の減速では、2 m/s で角へ入ると壁の手前で止まりきれず、
        # 曲がっている先の壁は帯に入らない (16:53 北東の折り返し、15:58 L2 西端)。false で従来の真っすぐの帯
        # ✎ 2026-12-31: 前方の上限を、MPPI が走る線に沿って測った空き (/mppi/line_ahead) でも許す。今の舵の弧だけで見ると、曲がる
        #   手前では正面の壁までの距離になり、MPPI が線に沿って出した速さをここで下げてしまう (計算で 1 周 1.0 秒の短縮が 0.2〜0.4 秒に減った)。
        #   位置が怪しい間は届かないので、弧の見方に戻る。強制ブレーキ (_front_aeb) はこの値を使わない
        self.declare_parameter('front_line_limit', False)
        self.declare_parameter('front_arc', False)
        self.declare_parameter('front_arc_curvature_full_steer', 1.4)   # 舵いっぱい (steer_norm ±1) の曲率 [1/m]、10/28 実測 R 0.72
        self.declare_parameter('front_arc_decel_mps2', 2.0)             # 見込む減速度 (実機の全ブレーキは 1.4〜2.0)
        self.declare_parameter('front_arc_latency_s', 0.15)             # 指令からブレーキが効き始めるまで
        self.declare_parameter('front_arc_max_len_m', 3.0)              # これより先の弧は見ない
        # ✎ 2026-11-07: 強制ブレーキの空きの候補に「この長さ [m] だけ切って、あとはまっすぐ」を足す (空 = 従来の一定の弧だけ)。
        #   一定の弧だけだと、0.70 m の狭い道や向きが 10〜20 度ずれた直線では 5 本の弧がどれも 2〜2.6 m で壁に当たり、
        #   2.5 m/s 以上で毎回強制ブレーキが立っていた (sim 段 3: 7〜10 回/本、壁 0)。向きを直してから進む道を空きとして数える
        self.declare_parameter('front_arc_turn_lengths_m', [0.0])
        # 「切って、まっすぐ」の曲率は今の速さで出せる横加速度までに抑える (曲率 ≤ これ / v²)。3 m/s で舵いっぱいは 12.6 m/s² で出せない
        self.declare_parameter('front_arc_turn_ay_mps2', 4.0)
        # ✎ 2026-12-27: 強制ブレーキの空きの候補に「減速しながら舵を切り増す道」を左右 1 本ずつ足す。曲率は その場の速さ v(s) で
        #   min(舵いっぱい, これ / v(s)²)、v(s)² = v² − 2 × front_arc_decel × s。南東の 180 度の折り返しでは車は 2.9 → 2.0 m/s に
        #   落としながら曲率 0.76 → 1.34 で回るのに、今の速さの曲率のままの弧しか見ていなくて、抜けられるのに毎回立っていた。0 = 足さない
        self.declare_parameter('front_arc_spiral_ay_mps2', 0.0)
        # 上限をかけている間は、スロットルを上限の速度の見込み (FF) + これまでにする。融合の速度が実際より低く出ると
        # (15:17 は 0.1〜0.2 vs 実 1〜2.2 m/s) PI が開けて上限の意味がなくなるため
        self.declare_parameter('front_arc_throttle_margin', 0.03)
        # 舵を左右どう切っても (今・±0.5・±1・0) 弧の距離で止まれない速度をこれだけ超えたら、目標によらず全ブレーキ
        # (front_arc のとき)。速度は融合と車輪の見積もりの大きい方 (15:17 は融合が 0.1〜0.2 に落ちて実 2.2 m/s で壁)。
        # 10/29 の録画の再生: v2.0 のきれいな周で 1 周 2 回 (北東の折り返しの出口・北の直線の東、どちらも壁まで 0.6〜1.0 m で 1.8〜2.2 m/s)、
        # v1.0 は 0 回。衝突の 0.2〜0.3 s 前に効く (15:17・16:53)。0 以下で無効
        self.declare_parameter('front_aeb_margin_mps', 0.2)
        # ✎ 2026-11-07 夜 (なぜ 5 回): 強制ブレーキの速さ。'max' = 融合と見積もりの大きい方 (10/29 の「融合が 0.1 に落ちた」対策)、
        #   'fusion' = 融合の速さ。ただし融合が見積もりの半分を割ったら (10/29 の落ち方) 大きい方。融合の張り付き・植木算を真因で
        #   直したので、見積もりの過大 (sim: 舵いっぱいの制動で +0.58 m/s) で立つ誤作動を除く
        self.declare_parameter('front_aeb_speed', 'max')

        # 前方が「他車」と分かっている場合、壁のように完全停止させず
        # 追走できる下限速度を残す。止まると救済扱いになるうえ、
        # overtake_controller が抜くための最低限の前進を保つため。
        self.declare_parameter('opponent_follow_min_speed_mps', 0.30)
        self.declare_parameter('opponent_info_timeout_s', 0.5)

        self.declare_parameter('max_speed_mps', 3.0)

        p = self.get_parameter
        self.rate = float(p('rate_hz').value)
        self.cmd_timeout = float(p('cmd_timeout_s').value)
        self.kp = float(p('speed_kp').value)
        _kpb = float(p('speed_kp_brake').value)
        self.kp_brake = self.kp if _kpb < 0.0 else _kpb
        # 走行中に変えられる値 (tune.py)
        live_params.attach(self, {
            'max_speed_mps': lambda v: setattr(self, 'max_speed', v),
            'speed_kp': lambda v: setattr(self, 'kp', v),
            'speed_kp_brake': lambda v: setattr(self, 'kp_brake', v),
            'speed_ki': lambda v: setattr(self, 'ki', v),
            'stop_brake_gain': lambda v: setattr(self, 'stop_brake_gain', v),
            'coast_brake': lambda v: setattr(self, 'coast_brake', max(0.0, min(1.0, v))),
            'breakaway_ramp_per_s': lambda v: setattr(self, 'breakaway_ramp', max(0.0, v)),
            'accel_limit_mps2': lambda v: setattr(self, 'accel_limit', max(0.0, v)),
            'breakaway_max': lambda v: setattr(self, 'breakaway_max', max(0.0, min(0.4, v))),
            # 2026-10-15: ブレーキの強さ・入り方を走行中に変える (なめらかな速度の検討)
            'max_brake_throttle': lambda v: setattr(self, 'max_brake', max(0.0, min(1.0, v))),
            'speed_brake_deadband': lambda v: setattr(self, 'brake_db', max(0.0, v)),
            'throttle_slew_per_s': lambda v: setattr(self, 'thr_slew', max(0.1, v))})
        self.brake_db = float(p('speed_brake_deadband').value)
        self.decel_ff = bool(p('decel_ff').value)
        self.dff_c0 = float(p('decel_ff_coast_c0').value); self.dff_c1 = float(p('decel_ff_coast_c1').value)
        self.dff_margin = float(p('decel_ff_margin_mps2').value); self.dff_tau = max(0.02, float(p('decel_ff_tau_s').value))
        self._dff_prev = None; self._dff_rate = 0.0
        self.i_reset_brake = bool(p('speed_i_reset_on_brake').value)
        self.ki = float(p('speed_ki').value)
        self.i_limit = float(p('speed_i_limit').value)
        self.stop_brake_gain = float(p('stop_brake_gain').value)
        self.stop_brake_min_v = float(p('stop_brake_min_speed_mps').value)
        self.coast_brake = max(0.0, min(1.0, float(p('coast_brake').value)))
        self.brake_hold_max = float(p('brake_hold_max_s').value)
        self.halt_brake = max(0.0, min(1.0, float(p('halt_brake').value)))
        self._halt_t = None        # /run が false になった時刻
        self._brakecmd_t = None    # 指令の brake が立ち始めた時刻
        self.breakaway_ramp = float(p('breakaway_ramp_per_s').value)
        self.accel_limit = float(p('accel_limit_mps2').value)
        self._tgt_ramp = 0.0
        self.breakaway_max = float(p('breakaway_max').value)
        self._still_t = 0.0        # 目標があるのに止まっている時間
        self._brake_t = 0.0        # 負のスロットルが続いている時間
        self._brake_rest = 0.0     # 中立を挟む残り時間
        self.ff_gain = float(p('throttle_ff_gain').value)
        self.ff_offset = float(p('throttle_ff_offset').value)
        self.ff_offset_rev = float(p('throttle_ff_offset_reverse').value)
        self.min_thr = float(p('min_throttle_to_move').value)
        self.max_thr = float(p('max_throttle').value)
        self.max_rev = float(p('max_reverse_throttle').value)
        self.max_brake = float(p('max_brake_throttle').value)
        self.rev_settle = float(p('reverse_settle_s').value)
        self._rev_t = None             # 最後に後退を指令した時刻 (monotonic)
        self.fb_guard_hold = float(p('fb_guard_hold_s').value)
        self.fb_guard_neg = float(p('fb_guard_neg_mps').value)
        self.fb_guard_doubt = bool(p('fb_guard_on_loc_doubt').value)
        self._fb_doubt_until = 0.0     # 速度の帰還を疑う期限 (monotonic、パラメータ fb_guard_hold_s の説明)
        self.steer_slew = float(p('steer_slew_per_s').value)
        self.thr_slew = float(p('throttle_slew_per_s').value)
        self.brake_slew = float(p('brake_slew_per_s').value)
        self.tc_on = bool(p('traction_control').value)
        self.tc_target = float(p('tc_slip_target').value)
        self.tc_gain = float(p('tc_gain').value)
        self.tc_min = float(p('tc_min_factor').value)
        self.front_limit_on = bool(p('front_speed_limit').value)
        self.front_stop = float(p('front_stop_distance_m').value)
        self.front_slow = float(p('front_slow_distance_m').value)
        self.front_min_speed = float(p('front_min_speed_mps').value)
        self.front_exempt = set(p('front_limit_exempt_sources').value or [])
        self.front_lidar_on = bool(p('front_lidar').value)
        self.front_lidar_hw = float(p('front_lidar_half_width_m').value)
        self.front_age_comp = bool(p('front_lidar_age_comp').value)
        self.front_ego = bool(p('front_lidar_ego_comp').value) and bool(p('front_arc').value)
        self.front_ego_dt = float(p('front_lidar_ego_period_s').value)
        self._ego = collections.deque(maxlen=50)   # (時刻, x, y, 向き): 速さとジャイロの積算 (約 1 秒ぶん)
        self._yaw_rate = 0.0
        self._pts = None                           # 最後のスキャンの (時刻, 点の x, 点の y)
        self._t_ego_calc = 0.0
        self._scan_age0 = 0.0            # 受け取った時点でのスキャンの古さ [s]
        self.front_lidar_rmin = float(p('front_lidar_min_range_m').value)
        self.front_timeout = float(p('front_sensor_timeout_s').value)
        self.front_arc = bool(p('front_arc').value)
        self.line_ahead = None           # (測った空き [m], 受けた時刻)
        if bool(p('front_line_limit').value):
            self.create_subscription(Float32, '/mppi/line_ahead', self.cb_line_ahead, 1)
        self.front_arc_k = float(p('front_arc_curvature_full_steer').value)
        self.front_arc_dec = float(p('front_arc_decel_mps2').value)
        self.front_arc_lat = float(p('front_arc_latency_s').value)
        self.front_arc_len = float(p('front_arc_max_len_m').value)
        self.front_arc_turns = [float(v) for v in p('front_arc_turn_lengths_m').value if float(v) > 0.0]
        self.front_arc_turn_ay = float(p('front_arc_turn_ay_mps2').value)
        self.front_arc_spiral = float(p('front_arc_spiral_ay_mps2').value)
        self.front_arc_margin = float(p('front_arc_throttle_margin').value)
        self.front_aeb_margin = float(p('front_aeb_margin_mps').value)
        self.front_aeb_speed = str(p('front_aeb_speed').value)
        self.opp_follow_min = float(p('opponent_follow_min_speed_mps').value)
        self.opp_timeout = float(p('opponent_info_timeout_s').value)
        self.max_speed = float(p('max_speed_mps').value)

        # --- 状態 ---
        self.commands = {}          # source → (DriveCommand, 受信時刻)
        self.run_enabled = False
        self.wheel_speed = 0.0
        self.slip_ratio = 0.0
        self.front_dist = float('inf')   # 超音波
        self.t_sonar = None
        self.lidar_front = float('inf')  # LiDAR の車幅の帯
        self.t_lidar = None
        self._scan_trig = None           # (点数, angle_min, 刻み, cos, sin)
        self._front_cap = None           # 前方の上限が目標を下げている間の上限速度 (パラメータ front_arc_throttle_margin)
        self.lidar_front_best = float('inf')   # 舵をどう切っても進める弧の距離の最大 (パラメータ front_aeb_margin_mps)
        self._aeb_t = None               # 強制ブレーキの開始時刻
        self._t_aeb_log = 0.0
        self._t_front_warn = 0.0
        self.opponent_ahead = False
        self.opponent_time = 0.0

        self.speed_i = 0.0
        self.out_steer = 0.0
        self.out_throttle = 0.0
        self.last_update = time.monotonic()
        self.disarmed = False

        # --- Subscriber ---
        self.create_subscription(DriveCommand, '/drive_cmd', self.cb_cmd, 20)
        self.create_subscription(Bool, '/run', self.cb_run, 10)
        self.create_subscription(VehicleStatus, '/vehicle_status', self.cb_status, 10)
        # 速度の帰還は sensor_fusion の速度 (空転を除く) を優先し、途絶えたら車輪速。
        # 車輪速のままだと空転中に「もう出ている」と読んでスロットルを戻し、実速度が目標に届かない
        # (sim を真値なしにして 1 周 12.7 → 15.5〜16.7 s に遅くなった、2026-09-28)
        self.fusion_speed = None
        self.t_fusion = None
        self.create_subscription(FusionState, '/fusion/state', self.cb_fusion, 10)
        self.create_subscription(Bool, '/fusion/loc_doubt', self.cb_loc_doubt, 10)
        if self.front_ego:
            self.create_subscription(Float32, '/imu/yaw_rate', self.cb_yaw_rate, 20)
        self.create_subscription(SurfaceState, '/surface_state/fast', self.cb_surface, 10)  # 滑り率を毎周期
        # 超音波は実機ドライバに合わせ BEST_EFFORT で購読する
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Range, '/sensors/sonar_front', self.cb_sonar, sensor_qos)
        if self.front_lidar_on:
            self.create_subscription(LaserScan, '/scan', self.cb_scan, sensor_qos)
        self.create_subscription(OpponentInfo, '/opponent_info', self.cb_opponent, 10)

        # --- Publisher ---
        self.pub = self.create_publisher(DriveCommand, '/actuator_cmd', 10)
        # スロットルの符号 (+1 前 / -1 後 / 0) が変わったときだけ出す。BT は前後進の入れ替わりを数えるのに
        # 50 Hz の /actuator_cmd を購読していた (✎ 2026-09-28、CPU 対策)。符号の決め方は BT と同じ ±0.05
        self.pub_sign = self.create_publisher(Int8, '/arbiter/throttle_sign', 10)
        self._last_sign = None
        self.pub_active = self.create_publisher(String, '/arbiter/selected_source', 10)
        self.pub_speed_target = self.create_publisher(Float32, '/arbiter/speed_target', 10)

        self.create_timer(1.0 / self.rate, self.update)
        self.get_logger().info("CmdArbiter started.")

    # -----------------------------------------------------------------
    def cb_cmd(self, msg: DriveCommand):
        self.commands[msg.source] = (msg, time.monotonic())

    def cb_run(self, msg: Bool):
        if msg.data != self.run_enabled:
            self.get_logger().info(f"/run = {msg.data}")
        if self.run_enabled and not msg.data:
            self._halt_t = time.monotonic()
        self.run_enabled = bool(msg.data)
        if not self.run_enabled:
            self.speed_i = 0.0

    def cb_status(self, msg: VehicleStatus):
        self.wheel_speed = msg.wheel_speed_mps

    def cb_fusion(self, msg: FusionState):
        self.fusion_speed = float(msg.speed_mps)
        self.t_fusion = self.get_clock().now()

    def cb_loc_doubt(self, msg: Bool):
        if msg.data and self.fb_guard_hold > 0.0 and self.fb_guard_doubt:
            self._fb_doubt_until = time.monotonic() + self.fb_guard_hold

    def _fb_doubtful(self, target):
        """速度の帰還が疑わしいか (パラメータ fb_guard_hold_s の説明)。前進中に融合の速度が負へ飛んだらここで期限を延ばす。"""
        if self.fb_guard_hold <= 0.0:
            return False
        now = time.monotonic()
        if (target > 0.05 and self.wheel_speed > 0.1 and self.fusion_speed is not None
                and self.fusion_speed < -self.fb_guard_neg):
            self._fb_doubt_until = now + self.fb_guard_hold
        return now < self._fb_doubt_until

    def _aeb_speed(self):
        vm, vw = self._measured_speed(), self.wheel_speed
        if self.front_aeb_speed == 'fusion' and not (vw > 0.3 and vm < 0.5 * vw):
            return vm
        return max(vm, vw)

    def _measured_speed(self):
        if self.t_fusion is not None and \
                (self.get_clock().now() - self.t_fusion).nanoseconds * 1e-9 < 0.2:
            if self._rev_t is not None and time.monotonic() - self._rev_t < self.rev_settle:
                return min(self.fusion_speed, self.wheel_speed)   # パラメータ reverse_settle_s の説明
            return self.fusion_speed
        return self.wheel_speed

    def cb_surface(self, msg: SurfaceState):
        self.slip_ratio = msg.slip_ratio

    def cb_sonar(self, msg: Range):
        self.front_dist = msg.range
        self.t_sonar = time.monotonic()

    def cb_scan(self, msg: LaserScan):
        r = np.asarray(msg.ranges, dtype=np.float32)
        key = (r.size, msg.angle_min, msg.angle_increment)
        if self._scan_trig is None or self._scan_trig[0] != key:
            a = msg.angle_min + np.arange(r.size) * msg.angle_increment
            self._scan_trig = (key, np.cos(a).astype(np.float32), np.sin(a).astype(np.float32))
        _, c, s = self._scan_trig
        with np.errstate(invalid='ignore'):
            x = r * c
            if self.front_arc:
                ok = np.isfinite(r) & (r > self.front_lidar_rmin)
                xs, ys = x[ok], (r * s)[ok]
                if self.front_ego:
                    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                    self._pts = (t if t > 0.0 else self._ros_now(), xs, ys)
                    self._ego_front()
                else:
                    self._arcs_from_points(xs, ys)
            else:
                k = (np.isfinite(r) & (r > self.front_lidar_rmin) & (x > 0.0)
                     & (np.abs(r * s) < self.front_lidar_hw))
                self.lidar_front = float(x[k].min()) if np.any(k) else float('inf')
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - st if st > 0.0 else 0.0
        self._scan_age0 = min(max(age, 0.0), 0.3)
        self.t_lidar = time.monotonic()

    def _arcs_from_points(self, xs, ys):
        """車から見た点 (xs, ys) から、今の舵の弧の距離と、舵をどう切っても進める弧の距離の最大を出す。"""
        self.lidar_front = self._arc_distance(xs, ys, self.front_arc_k * self.out_steer)
        # ✎ 2026-11-07: 候補の弧の曲率は今の速さで出せる横加速度まで (曲率 ≤ front_arc_turn_ay_mps2 / v²、front_arc_turns を
        #   使うときだけ)。前は舵いっぱいの弧 (半径 0.71 m) を速さに関係なく数え、2 m/s で正面 1.5 m の広い壁でも
        #   「U ターンで抜けられる」とみて強制ブレーキが立たなかった
        v_now = max(0.3, abs(self._aeb_speed()))
        k_cap = self.front_arc_turn_ay / (v_now * v_now) if self.front_arc_turns else float('inf')
        k_now = self.front_arc_k * self.out_steer
        best = self._arc_distance(xs, ys, math.copysign(min(abs(k_now), k_cap), k_now)) if self.front_arc_turns else self.lidar_front
        for q in (-1.0, -0.5, 0.0, 0.5, 1.0):
            if best == float('inf'):
                break
            kq = math.copysign(min(abs(self.front_arc_k * q), k_cap), q) if q != 0.0 else 0.0
            best = max(best, self._arc_distance(xs, ys, kq))
            if q == 0.0 or not self.front_arc_turns:
                continue
            for lt in self.front_arc_turns:
                if best == float('inf'):
                    break
                best = max(best, self._turn_then_straight(xs, ys, kq, lt))
        if self.front_arc_spiral > 0.0 and best < self.front_arc_len:
            for sgn in (1.0, -1.0):
                best = max(best, self._spiral_distance(xs, ys, v_now, sgn))
        self.lidar_front_best = best

    def _spiral_distance(self, x, y, v, sgn):
        """減速しながら切り増す道に沿って、帯に入る最も近い点までの道のり。パラメータ front_arc_spiral_ay_mps2 の説明"""
        ds = 0.1
        s = np.arange(0.0, self.front_arc_len, ds)
        v2 = np.maximum(0.25, v * v - 2.0 * self.front_arc_dec * s)
        kap = sgn * np.minimum(self.front_arc_k, self.front_arc_spiral / v2)
        th = np.cumsum(kap) * ds
        px, py = np.cumsum(np.cos(th)) * ds, np.cumsum(np.sin(th)) * ds
        k = np.hypot(x, y) < self.front_arc_len + self.front_lidar_hw
        if not np.any(k):
            return float('inf')
        hit = ((px[:, None] - x[k]) ** 2 + (py[:, None] - y[k]) ** 2 < self.front_lidar_hw ** 2).any(axis=1)
        return float(s[int(np.argmax(hit))]) if hit.any() else float('inf')

    def _ros_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_line_ahead(self, msg: Float32):
        self.line_ahead = (float(msg.data), time.monotonic())

    def cb_yaw_rate(self, msg: Float32):
        self._yaw_rate = msg.data

    def _ego_step(self):
        """速さとジャイロで車の動きを積む (update のたびに呼ぶ)。"""
        t = self._ros_now()
        if not self._ego:
            self._ego.append((t, 0.0, 0.0, 0.0))
            return
        t0, x, y, th = self._ego[-1]
        dt = t - t0
        if dt <= 0.0:
            return
        v, w = self._measured_speed(), self._yaw_rate
        m = th + 0.5 * w * dt
        self._ego.append((t, x + v * math.cos(m) * dt, y + v * math.sin(m) * dt, th + w * dt))

    def _ego_front(self):
        """最後のスキャンの点を今の車から見た位置へ移して、前方の距離を引き直す。パラメータ front_lidar_ego_comp の説明"""
        self._t_ego_calc = time.monotonic()
        self._ego_step()
        ts, xs, ys = self._pts
        h = list(self._ego)
        a, b = h[0], h[-1]
        for q in reversed(h):                      # 測った時刻をはさむ 2 点の間を直線で補う
            a = q
            if q[0] <= ts:
                break
            b = q
        k = 0.0 if b[0] <= a[0] else min(1.0, max(0.0, (ts - a[0]) / (b[0] - a[0])))
        sx, sy, sth = (a[i] + (b[i] - a[i]) * k for i in (1, 2, 3))
        _, nx, ny, nth = h[-1]
        c, s = math.cos(sth), math.sin(sth)
        wx, wy = sx + c * xs - s * ys - nx, sy + s * xs + c * ys - ny
        c, s = math.cos(nth), math.sin(nth)
        self._arcs_from_points(c * wx + s * wy, -s * wx + c * wy)

    def _moved_since_scan(self, now):
        """スキャンを測ってから前へ進んだ距離 [m]。パラメータ front_lidar_age_comp の説明"""
        if self.front_ego or not self.front_age_comp or self.t_lidar is None:   # ego_comp では点の側で直してある
            return 0.0
        return max(0.0, self._measured_speed()) * (self._scan_age0 + now - self.t_lidar)

    def _turn_then_straight(self, x, y, kappa, lt):
        """曲率 kappa で lt [m] 進み、そのあとまっすぐ進む道に沿って、帯に入る最も近い点までの道のり (front_arc_turn_lengths_m)。"""
        if abs(kappa) < 0.05:
            return self._arc_distance(x, y, 0.0)
        L = self.front_arc_len
        d1 = self._arc_distance_upto(x, y, kappa, min(lt, L))
        if d1 < lt or lt >= L:
            return d1
        th = kappa * lt                                   # 弧の終わりの向きと位置
        px, py = math.sin(th) / kappa, (1.0 - math.cos(th)) / kappa
        c, s = math.cos(th), math.sin(th)
        u = (x - px) * c + (y - py) * s                    # 弧の終わりから見た前後・左右
        v = -(x - px) * s + (y - py) * c
        k = (u > 0.0) & (np.abs(v) < self.front_lidar_hw) & (u < L - lt)
        return lt + float(u[k].min()) if np.any(k) else float('inf')

    def _arc_distance_upto(self, x, y, kappa, lmax):
        hw = self.front_lidar_hw
        R = 1.0 / kappa
        dy = y - R
        lat = np.abs(np.hypot(x, dy) - abs(R))
        phi = np.arctan2(x, -dy) if R > 0 else np.arctan2(x, dy)
        sarc = phi * abs(R)
        k = (lat < hw) & (phi > 0.0) & (sarc < lmax)
        return float(sarc[k].min()) if np.any(k) else float('inf')

    def _arc_distance(self, x, y, kappa):
        """曲率 kappa の弧 (左 +) に沿って、帯 (左右 front_lidar_half_width_m) に入る最も近い点までの弧長。"""
        hw = self.front_lidar_hw
        if abs(kappa) < 0.05:
            k = (x > 0.0) & (np.abs(y) < hw) & (x < self.front_arc_len)
            return float(x[k].min()) if np.any(k) else float('inf')
        R = 1.0 / kappa                  # 中心は (0, R)
        dy = y - R
        lat = np.abs(np.hypot(x, dy) - abs(R))
        # 中心から見た角度を、車の位置 (0,0) を 0 として進む向きに測る
        phi = np.arctan2(x, -dy) if R > 0 else np.arctan2(x, dy)
        k = (lat < hw) & (phi > 0.0)
        sarc = phi * abs(R)
        k &= sarc < self.front_arc_len
        return float(sarc[k].min()) if np.any(k) else float('inf')

    def _front_distance(self):
        """超音波と LiDAR の新しい方の近い距離 (無ければ inf)。パラメータ front_lidar の説明"""
        now = time.monotonic()
        d = float('inf')
        if self.t_sonar is not None and now - self.t_sonar < self.front_timeout and self.front_dist == self.front_dist:
            d = min(d, self.front_dist)
        if self.t_lidar is not None and now - self.t_lidar < self.front_timeout:
            d = min(d, max(0.0, self.lidar_front - self._moved_since_scan(now)))
        elif self.front_lidar_on and self.run_enabled and now - self._t_front_warn > 2.0:
            self._t_front_warn = now
            self.get_logger().warn('前方の LiDAR (/scan) が途絶えている: 前方距離の速度制限が効かない')
        return d

    def _front_seen(self):
        return self.t_lidar is not None and time.monotonic() - self.t_lidar < self.front_timeout

    def cb_opponent(self, msg: OpponentInfo):
        # 前方が「他車」と分かっていれば、壁として完全停止させない
        self.opponent_ahead = bool(
            msg.detected and msg.rel_position == OpponentInfo.RELPOS_AHEAD)
        self.opponent_time = time.monotonic()

    def _opponent_fresh(self):
        return (self.opponent_ahead
                and time.monotonic() - self.opponent_time < self.opp_timeout)

    # =================================================================
    def _select(self):
        """期限内の指令のうち最も優先度が高いものを返す。"""
        now = time.monotonic()
        best = None
        best_pri = -1
        for source, (msg, t) in list(self.commands.items()):
            timeout = msg.timeout_s if msg.timeout_s > 0.0 else self.cmd_timeout
            if now - t > timeout:
                continue
            if msg.priority > best_pri:
                best = msg
                best_pri = msg.priority
        return best

    # =================================================================
    def update(self):
        now = time.monotonic()
        dt = max(1e-3, min(0.2, now - self.last_update))
        self.last_update = now
        if self.front_ego:
            self._ego_step()
            if (self._pts is not None and self.t_lidar is not None and now - self.t_lidar < self.front_timeout
                    and now - self._t_ego_calc >= self.front_ego_dt - 0.005 and self.run_enabled):
                self._ego_front()

        cmd = self._select()

        out = DriveCommand()
        out.header.stamp = self.get_clock().now().to_msg()
        out.source = 'arbiter'
        out.use_raw_throttle = True

        # --- 停止条件 ---
        if not self.run_enabled or cmd is None:
            halting = (not self.run_enabled and self.halt_brake > 0.0 and self._halt_t is not None
                       and time.monotonic() - self._halt_t < self.brake_hold_max
                       and self._measured_speed() > self.stop_brake_min_v)
            if halting:
                self.out_throttle = self._slew(self.out_throttle, -self.halt_brake, self.brake_slew * dt)
                self.out_steer = self._slew(self.out_steer, 0.0, self.steer_slew * dt)
            else:
                if not self.run_enabled and self._halt_t is not None and self._measured_speed() <= self.stop_brake_min_v:
                    self._halt_t = None
                self._decay_to_neutral(dt)
            out.steer_norm = self.out_steer
            out.throttle_norm = self.out_throttle
            out.disarm = (not self.run_enabled) and not halting and abs(self.out_throttle) < 0.02
            self._publish_out(out)
            self._publish_debug('<none>' if cmd is None else cmd.source, 0.0)
            return

        if cmd.disarm:
            self.out_throttle = 0.0
            self.speed_i = 0.0
            out.steer_norm = self.out_steer
            out.throttle_norm = 0.0
            out.disarm = True
            self._publish_out(out)
            self._publish_debug(cmd.source, 0.0)
            return

        # --- 目標スロットルの算出 ---
        if cmd.use_raw_throttle:
            target_thr = max(-1.0, min(1.0, cmd.throttle_norm))
            speed_target = 0.0
            self.speed_i = 0.0
        else:
            speed_target = max(-self.max_speed, min(self.max_speed, cmd.speed_mps))
            if speed_target < -0.05:
                self._rev_t = now
            limited = self._apply_front_limit(speed_target, cmd.source)
            self._front_cap = limited if (self.front_arc and limited < speed_target - 0.05) else None
            speed_target = limited
            if self.accel_limit > 0.0 and speed_target > 0.0:
                if speed_target > self._tgt_ramp:
                    self._tgt_ramp = min(speed_target, max(self._tgt_ramp, self._measured_speed()) + self.accel_limit * dt)
                else:
                    self._tgt_ramp = speed_target
                speed_target = self._tgt_ramp
            else:
                self._tgt_ramp = max(0.0, speed_target)
            target_thr = self._speed_to_throttle(speed_target, dt)
            if self._front_cap is not None and self._front_cap > 1e-3 and target_thr > 0.0:
                target_thr = min(target_thr, self._front_cap * self.ff_gain + self.ff_offset + self.front_arc_margin)

        if cmd.brake:
            # ✎ 2026-10-29: 前は 0 (中立の惰行) だけで、実機の 1.9 m/s から 0.7 m/s2 しか落ちず L2 西端の壁へ当たった
            # (MPPI の再位置決め停止)。走っていれば /run 停止と同じブレーキを brake_hold_max_s までかける。
            # 長く押し続けると FW が後退へ切り替えるので時間で打ち切る
            if self._brakecmd_t is None:
                self._brakecmd_t = time.monotonic()
            hold = (self.halt_brake > 0.0 and time.monotonic() - self._brakecmd_t < self.brake_hold_max
                    and self._measured_speed() > self.stop_brake_min_v)
            target_thr = -self.halt_brake if hold else 0.0
            self.speed_i = 0.0
        else:
            self._brakecmd_t = None

        if self._front_aeb(cmd.source, speed_target, cmd.use_raw_throttle):
            target_thr = -self.max_brake
            self.speed_i = 0.0

        # --- トラクション制御 ---
        if self.tc_on and target_thr > 0.0 and self.slip_ratio > self.tc_target:
            excess = self.slip_ratio - self.tc_target
            factor = max(self.tc_min, 1.0 - self.tc_gain * excess)
            target_thr *= factor

        # --- 出力レンジのクランプ ---
        if target_thr > 0.0:
            target_thr = min(target_thr, self.max_thr)
        else:
            braking = self.max_brake > 0.0 and speed_target >= 0.0 and self._measured_speed() > 0.3
            target_thr = max(target_thr, -(self.max_brake if braking else self.max_rev))

        # --- スルーレート制限 ---
        # 減速側は速く反応させないと衝突を避けられない
        slew = self.brake_slew if abs(target_thr) < abs(self.out_throttle) else self.thr_slew
        self.out_throttle = self._slew(self.out_throttle, target_thr, slew * dt)

        target_steer = max(-1.0, min(1.0, cmd.steer_norm))
        self.out_steer = self._slew(self.out_steer, target_steer,
                                    self.steer_slew * dt)

        out.steer_norm = float(self.out_steer)
        out.throttle_norm = float(self.out_throttle)
        out.brake = bool(cmd.brake)
        self._publish_out(out)
        self._publish_debug(cmd.source, speed_target)

    # =================================================================
    def _speed_to_throttle(self, target, dt):
        """フィードフォワード + PI。ESC は開ループなので実速度で補正する。"""
        ff = target * self.ff_gain + (self.ff_offset if target > 1e-3 else
                                      -self.ff_offset_rev if target < -1e-3 else 0.0)

        doubtful = self._fb_doubtful(target)
        # 目標の下がり方 (減速の見込み)
        if self._dff_prev is not None and dt > 1e-4:
            r = (target - self._dff_prev) / dt
            self._dff_rate += min(1.0, dt / self.dff_tau) * (r - self._dff_rate)
        self._dff_prev = target
        err = target - self._measured_speed()
        if not (doubtful and err > 0.0):
            self.speed_i += err * dt
        self.speed_i = max(-self.i_limit, min(self.i_limit, self.speed_i))

        if self.i_reset_brake and err < -max(self.brake_db, 0.05):
            self.speed_i = min(self.speed_i, 0.0)
        if self.brake_db > 0.0:
            # P は常に kp、不感帯を超えた減速側だけ kp_brake との差を上乗せ
            thr = (ff + self.kp * err + (self.kp_brake - self.kp) * min(0.0, err + self.brake_db)
                   + self.ki * self.speed_i)
        else:
            kp = self.kp_brake if err < 0.0 else self.kp
            thr = ff + kp * err + self.ki * self.speed_i

        # 停止指令のときは積分項ごとゼロにする (クリープ防止)
        if abs(target) < 1e-3:
            self.speed_i = 0.0
            v = self._measured_speed()
            if doubtful:
                v = max(v, self.wheel_speed)   # 帰還が低く出ていても止まる側へ倒す
            if self.stop_brake_gain > 0.0 and v > self.stop_brake_min_v:
                return -max(self.min_thr, self.stop_brake_gain * v)
            return 0.0

        if self.decel_ff and target > 1e-3:
            v = self._measured_speed()
            a_coast = self.dff_c0 + self.dff_c1 * max(0.0, v)
            if -self._dff_rate > a_coast + self.dff_margin and v > target:
                thr = min(thr, 0.0)          # 0 以下 → 下の coast_brake でブレーキ
                if time.monotonic() - getattr(self, '_t_dff_log', 0.0) > 1.0:
                    self._t_dff_log = time.monotonic()
                    self.get_logger().info(f'減速の見込み: 目標 {target:.2f} が {self._dff_rate:+.2f} m/s² (惰行 {a_coast:.2f})・実 {v:.2f} → ブレーキ')
            elif -self._dff_rate > 0.8 and time.monotonic() - getattr(self, '_t_dff_log2', 0.0) > 1.0:
                self._t_dff_log2 = time.monotonic()
                self.get_logger().info(f'減速の見込み (立たず): 目標 {target:.2f} 下がり {self._dff_rate:+.2f} m/s² 惰行 {a_coast:.2f} 実 {v:.2f} dt {dt:.3f}')
        if doubtful and target > 1e-3:
            # 帰還が疑わしい間は見込みのスロットルまで (下げる側の P・積分はそのまま効かせる)
            thr = min(thr, ff)
        if self.breakaway_ramp > 0.0:
            if target > 0.15 and abs(self._measured_speed()) < 0.08 and not doubtful:
                self._still_t += dt
                if self._still_t > 0.2:
                    thr = max(thr, 0.0) + min(self.breakaway_max, self.breakaway_ramp * (self._still_t - 0.2))
            else:
                self._still_t = 0.0
        if (self.coast_brake > 0.0 and target > 1e-3 and thr <= 0.0
                and self._measured_speed() > self.stop_brake_min_v):
            thr = min(thr, -self.coast_brake)
        if target > 1e-3 and self.brake_hold_max > 0.0:
            if self._brake_rest > 0.0:
                self._brake_rest -= dt
                thr = max(thr, 0.0)
            elif thr < 0.0:
                self._brake_t += dt
                if self._brake_t >= self.brake_hold_max:
                    self._brake_t = 0.0
                    self._brake_rest = 0.15
                    thr = 0.0
            else:
                self._brake_t = 0.0

        # デッドバンド以下では動かないので最低スロットルを保証する
        if 0.0 < thr < self.min_thr:
            thr = self.min_thr
        elif -self.min_thr < thr < 0.0:
            thr = -self.min_thr
        return thr

    def _apply_front_limit(self, speed_target, source=''):
        """前方障害物までの距離で速度上限をかける。後退時は適用しない。"""
        if not self.front_limit_on or speed_target <= 0.0:
            return speed_target
        if source in self.front_exempt:
            return speed_target
        d = self._front_distance()
        if self.line_ahead is not None:
            age = time.monotonic() - self.line_ahead[1]
            if age < 0.15 and self._front_seen():
                d = max(d, self.line_ahead[0] - max(0.0, self._measured_speed()) * age)
        if not (d == d) or d == float('inf'):   # NaN / inf
            return speed_target

        # 前方が他車と分かっている場合は完全停止させず追走下限を残す。
        # 壁なら止まってよいが、他車で止まると救済扱いになり、
        # overtake_controller も抜くための前進ができなくなる。
        floor = self.opp_follow_min if self._opponent_fresh() else 0.0

        if d <= self.front_stop:
            return floor
        low = max(self.front_min_speed, floor)
        cap = speed_target
        if d < self.front_slow:
            ratio = (d - self.front_stop) / (self.front_slow - self.front_stop)
            cap = low + ratio * (speed_target - low)
        if self.front_arc and self.front_arc_dec > 0.0:
            # v*遅れ + v^2/(2a) = d - 停止距離 を v について解く
            a, tl = self.front_arc_dec, self.front_arc_lat
            v_stop = -a * tl + math.sqrt((a * tl) ** 2 + 2.0 * a * (d - self.front_stop))
            cap = min(cap, max(low, v_stop))
        return min(speed_target, max(floor, cap))

    def _front_aeb(self, source, speed_target, raw):
        """前方の強制ブレーキ。パラメータ front_aeb_margin_mps の説明"""
        now = time.monotonic()
        if (not self.front_arc or self.front_aeb_margin <= 0.0 or self.max_brake <= 0.0 or raw
                or speed_target < 0.0 or source in self.front_exempt
                or self.t_lidar is None or now - self.t_lidar >= self.front_timeout):
            self._aeb_t = None
            return False
        v = self._aeb_speed()
        d = max(0.0, self.lidar_front_best - self._moved_since_scan(now))
        if v <= self.stop_brake_min_v or not (d == d) or d == float('inf'):
            self._aeb_t = None
            return False
        a, tl = self.front_arc_dec, self.front_arc_lat
        v_stop = 0.0 if d <= self.front_stop else -a * tl + math.sqrt((a * tl) ** 2 + 2.0 * a * (d - self.front_stop))
        if v <= v_stop + self.front_aeb_margin:
            self._aeb_t = None
            return False
        if self._aeb_t is None:
            self._aeb_t = now
        if self.brake_hold_max > 0.0 and now - self._aeb_t > self.brake_hold_max:
            return False                 # 長く押し続けると FW が後退へ切り替える
        if now - self._t_aeb_log > 1.0:
            self._t_aeb_log = now
            self.get_logger().warn(f'前方 {d:.2f} m で {v:.2f} m/s (止まれるのは {v_stop:.2f}): 強制ブレーキ')
        return True

    def _decay_to_neutral(self, dt):
        self.out_throttle = self._slew(self.out_throttle, 0.0, self.brake_slew * dt)
        self.out_steer = self._slew(self.out_steer, 0.0, self.steer_slew * dt)
        self.speed_i = 0.0

    @staticmethod
    def _slew(current, target, max_delta):
        delta = target - current
        if delta > max_delta:
            return current + max_delta
        if delta < -max_delta:
            return current - max_delta
        return target

    def _publish_out(self, out):
        self.pub.publish(out)
        t = out.throttle_norm
        sign = 1 if t > 0.05 else (-1 if t < -0.05 else 0)
        if sign != self._last_sign:
            self._last_sign = sign
            self.pub_sign.publish(Int8(data=sign))

    def _publish_debug(self, source, speed_target):
        s = String()
        s.data = source
        self.pub_active.publish(s)
        f = Float32()
        f.data = float(speed_target)
        self.pub_speed_target.publish(f)


def main(args=None):
    rclpy.init(args=args)
    node = CmdArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
