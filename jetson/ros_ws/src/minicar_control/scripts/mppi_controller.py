#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
弧長刻み MPPI コントローラ (実行層 SS5・唯一の追従器)。

ソルバ本体は mppi_core.py (ROS 非依存の純関数)。このノードは購読と
publish だけを持つ薄い殻で、以下を行う:

  - /route/reference (route_guide) を参照線に、/fusion/local_map を
    SDF に前処理して mppi_core.solve() を 30 Hz で回す
  - 目標速度は摩擦円 + 路面 + free_ahead だけから決める (M1: 幾何項なし)
  - 他車 (/opponent_info) をカプセルとして渡す。予選では入力が来ないので
    他車項は恒等的に 0 (コードパスの差はゼロ: M5)
  - 判断層の意図 (/behavior/gate_direction, /overtake/offset) を
    横オフセット 1 本として渡す (権限分離: 判断層は「行くな」しか言えない)
  - 参照線の前方が局所地図の障害物 (他車・落下物) でふさがっていたら、
    判断層の指示を待たずに自分で回り込む: コリドー帯を広げ、参照線への
    引き戻しを弱め、操舵サンプルを広げる。どちら側へ抜けるかはサンプリング
    が壁と障害物のコストで決める。予選・決勝の区別はしない (9/27)
  - ゴール後 (/behavior/finish_cooldown が来ている間) は、横オフセットを
    コースの端側に取り、速度上限を一定の減速で 0 まで下げる。
    その場で急停止すると後続車に追突される (9/27 の 2 台レースで実際に起きた)
  - 自己診断 (/mppi/healthy): solve p95 超過・N_eff 異常・入力欠落で
    False を publish し、BT が path_follow (Pure Pursuit) へ縮退させる

予選構成 Q と決勝構成 F の差は「他車入力の有無」「判断層の有効/無効」
だけで、このノードに if 予選 のような分岐は無い。
"""

import math
import os
import sys
import time
from collections import deque

import numpy as np
import cv2

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from minicar_common import live_params
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int8
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from minicar_msgs.msg import (FusionState, OpponentInfo, PlanStatus,
                              SurfaceState, ZoneState)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_LANE_FOLLOW, steer_map_from_params, steer_to_norm)
import mppi_core
from line_sight import line_sight, shift_points


class MppiController(ControllerBase):
    TUNABLE_CORE = ('w_cte', 'w_head', 'w_v', 'w_v_under_frac', 'w_wall',
                    'w_obs', 'w_bound', 'w_dsteer', 'w_steer', 'w_term',
                    'smooth_window', 'lp_cutoff_hz', 'lambda_temp',
                    'w_wall_hard', 'wall_hard_m',
                    'arc_step2_m', 'n_steps1', 'cost_decay',   # 二段の刻み・距離減衰 (G0 ③)
                    'rollout_a_accel', 'rollout_a_decel',  # 予測内の加減速上限 (高速前提ではプラントに合わせる)
                    'disc_radius_m', 'wall_floor_m', 'wall_inf_m',   # 車体の幾何 (シャシを替えるとき。既定は M-05)
                    'v_out_steps')                          # 速度指令に平均する先頭の手数 (2026-10-15)


    def __init__(self):
        super().__init__('mppi_controller', 'mppi',
                         PRIORITY_LANE_FOLLOW, rate_hz=30.0)

        d = self.declare_parameter
        # --- ソルバ (既定は mppi_core.DEFAULT_PARAMS と同値) ---
        d('n_samples', 96)
        d('n_steps', 15)
        d('arc_step_m', 0.10)
        d('sigma_steer', 0.10)
        d('sigma_speed', 0.15)
        d('neff_target_frac', 0.15)
        d('seed_base', 12345)         # 周期番号と合成して seed にする (Q3)
        # --- 車両 (★実現率と τ は Phase 2 の実測で差し替える) ---
        d('wheelbase_m', 0.210)
        d('max_steer_rad', 0.42)
        d('steer_scale', 2.4)
        d('steer_tau_s', 0.06)
        # 舵のむだ時間の補償 [s] (0 = 無効)。直近この時間に出した舵の指令はまだ車に効いていないとみなし、
        # その指令で姿勢を先へ進めた所からロールアウトを始める。2026-10-14: 実機の直線の振れ (L2 28〜35 度・L3 24〜28 度) は
        # sim の舵のむだ時間を 0.05 → 0.10 s にすると近づいた (9 → 17〜26 度)
        d('delay_comp_s', 0.0)
        # 舵の指令 ↔ 曲率 [1/m] の表 (左 +)。3 点以上あれば、解いた舵角を曲率 tan(舵角)/L にしてこの表で指令に直し、
        # 舵角の上限も表の端の曲率 (左右の小さい方) から決める (steer_scale は使わない)。[0.0] で従来の steer_scale の比例。
        # ✎ 2026-10-30: 10/28 の機械変更の後、実機の舵は途中 (0.1〜0.7) が比例の見込みより 2 割よく曲がり、端は頭打ち
        #   (10/29 の録画、vehicle_m05real.yaml の表)。比例のままでは途中と端の両方は合わせられない
        d('steer_map_cmd', [0.0])
        d('steer_map_kappa', [0.0])
        d('steer_realization', 1.0)
        d('steer_realization_right', -1.0)   # 右だけ別の実現率 (負なら左右同じ)
        # --- 速度計画 (摩擦円と路面だけ。幾何の項は存在しない: M1) ---
        d('ay_limit', 8.20)           # planning.yaml の実測掃引値と揃える
        d('v_max', 3.0)
        d('v_min', 0.35)
        d('decel', 2.5)
        # 縦の応答遅れの補償 [s]。指令速度を「今から v·speed_lead_s 先までの目標速度の最小」で
        # 抑える。0 で無効 (従来どおり)。ESC+車体の一次遅れで制動が遅れ、減速度を上げるほど
        # ヘアピンの入口でふくらむ (sim 2026-09-26: 計画 6 m/s² に対し実効 1.6 m/s²)。
        d('speed_lead_s', 0.0)
        # 加速側の摩擦円 [m/s²]。現在速度から前向きに「横加速度の残りで出せる加速」だけ
        # 速度を上げた形を作り、遅れ補償の窓の先の値で指令を抑える。0 で無効 (従来どおり)。
        # FF は加速すると前輪の横グリップが減り、ヘアピン出口でふくらむ (sim 2026-09-26、6 m/s の車両)。
        d('accel_plan_mps2', 0.0)
        # 後ろ向き制動パスにも摩擦円をかける (曲がりながらの区間は減速度を減らして早めに落とす)。
        # false で従来どおり (直線と同じ decel)。sim 2026-09-27: 坂道のヘアピン手前で止まりきれなかった。
        d('brake_friction_circle', False)
        # route_guide の地図上の速度上限 (PlanStatus.target_speed_mps > 0) を守る。false で従来どおり。
        d('use_route_speed_cap', False)
        d('stop_margin_m', 0.18)
        # ✎ 2026-12-31: 前方の空きを、車の正面ではなく参照線に沿って測る (line_sight.py)。/fusion/pose_sure が True の間だけ。
        # 怪しい間・届かない間は今までの free_ahead に戻す。route_guide の far_preview_m > 0 が要る
        d('line_sight', False)
        d('line_sight_max_m', 4.1)
        d('line_sight_half_m', 0.15)
        d('lidar_mount_x_m', 0.0)           # fusion.yaml と同じ値にする
        d('lidar_mount_y_m', 0.0)
        d('lidar_mount_yaw_rad', 0.0)
        d('k_vehicle_1pm', 2.13)      # 参照曲率がこれ超の区間は実現可能性で減速
        # 実現可能性係数 (k_veh/k)^γ の指数。1.0 はヘアピン頂点 0.4 m/s まで
        # 落として 14.3s/周、現行スタック (係数なし ≈ γ0) は 12.8s/周で
        # 救済 0 のため、sim ベンチで掃引して決める。
        d('k_feas_gamma', 0.5)
        # 地平ターゲットの並べ方。true: 現在位置からの区間最小 (running min。
        # 追従が崩れて s が進まない場面でコーナー中に加速目標が入らない保守側)。
        # false: 弧長位置の直接引き (コーナー立ち上がりが速い)。
        d('horizon_running_min', True)
        d('f_low_mu', 0.65)
        d('f_high_mu', 0.9)
        d('f_rough', 0.7)
        d('f_narrow', 0.75)
        d('f_light', 0.85)
        d('f_slope', 0.9)
        d('health_speed_floor', 0.45)
        d('start_ramp_s', 1.0)
        d('v_start', 0.7)
        # --- 意図 (判断層からの横オフセット) ---
        d('gate_offset_m', 0.16)
        d('offset_timeout_s', 0.5)
        # --- 参照線上の障害物 (MPPI 自身の判断、予選・決勝の区別なし) ---
        # 測距で見えた「壁につながっていない小さな塊」を他車用のカプセルとして
        # コストに入れる。進路をふさいでいて横に 1 台分の空きがあれば回り込み
        # (コリドーを広げ、空きの大きい側へ寄せる)、無ければ距離で速度上限をかけて
        # 後ろにつく。⑤狭い道では回り込まない。
        # ★9/27 の初版 (参照線上の空きだけで判定し、壁の近くでもコリドーを広げた) は
        #   2 台レースで壁への接触が増えて不採用。この版はそれを直したもの
        d('avoid_enable', True)
        d('avoid_pass_gap_m', 0.45)    # 横をすり抜けるのに要る空き (車幅 0.19 + 両側 0.13)
        # 回り込みに入るのは、参照線が前方 avoid_pass_straight_m でほぼまっすぐ
        # (曲がりが avoid_pass_turn_rad 以下) で、相手が目標速度より十分遅いときだけ。
        # コーナーで回り込みに入ると壁に当たった (ゴースト対戦 A 3 本目まで)
        d('avoid_pass_straight_m', 2.0)
        d('avoid_pass_turn_rad', 0.35)
        d('avoid_pass_speed_frac', 0.8)  # 相手の速度 < これ × 自分の目標速度 のときだけ抜く
        d('avoid_corridor_half_m', 0.55)  # 回り込み中のコリドー帯
        # 回り込みの寄せ先の上限 [m] (✎ 2026-09-29)。寄せ先は「相手の端 + 空きの半分」で、L1 の南は駐車枠の
        # ピットへ開いているので空きが大きく見え、寄せ先が車線の外 (y 0.66) になって壁項・帯と引き合い、
        # 横に ±0.25 m 揺れて 1.1〜2.2 m/s しか出ず、3.5 s かけても並べなかった。車線 1.4 m の中の 0.35 m に
        d('avoid_pass_offset_max_m', 0.35)
        # 広く回り込んでよい区域と、その中の寄せ先の上限 (✎ 2026-09-29)。⑦でこぼこ道の左の縦の区間
        # (外壁 x 0〜仕切り x 1.70、幅 1.7 m) は内側のでこぼこ道の上を通って抜ける (次の L1 の直線につながる)。
        # まっすぐな所は約 2.8 m しかなく「前方 2 m がまっすぐ」を満たす間が 0.8 m しかない ── 区域の中では
        # まっすぐの条件を外し、下の左の角で曲がり始めても回り込みを続けて L1 の直線で抜き切る
        d('avoid_wide_pass_boxes', '0.0,0.5,1.9,4.9')
        d('avoid_wide_pass_offset_m', 0.6)
        # 回り込みを始めるのは、前の車との距離が実際に縮まっているときだけ (直近 avoid_closing_window_s の
        # 車間の減り方 [m/s])。✎ 2026-09-29: 同じ 2.5 m/s で走る前の車を、角を回る間の推定のずれで 0.65〜1.9 m/s と
        # 見て回り込みを始め、並べずに戻るのを繰り返して L1 (駐車場の横) で蛇行した (MPPI 2 台の 3 台 safe)
        d('avoid_pass_min_closing_mps', 0.3)
        # 止まった車を避ける (N11、✎ 2026-09-30、ユーザー「止まるんじゃなくて避ける対応が必要」): 前の車の見積もり (速く追う方) が
        # avoid_static_speed_mps 未満なら止まった車とみなし (avoid_static_hold_s 保つ)、走っている車のための回り込みの条件 (前方が
        # まっすぐ・車間が縮まる・回り込まない区域・⑤の区間) を外して空きの足りる側から避ける。仕切りのある狭い車線と坂道
        # (avoid_static_no_pass_boxes) は横へ抜けられないので止まる
        d('avoid_static_speed_mps', 0.3)
        d('avoid_static_hold_s', 1.5)
        d('avoid_static_no_pass_boxes', '2.5,4.6,5.0,6.2;5.8,2.7,7.2,3.9')
        # ⑤とその手前 (右上の角〜入口) で後ろにつくときは前の車と等速: 速さ ≤ 前の車 + narrow_follow_gain × 車間の余り
        # (N6、ユーザー「狭い道は前の相手と等速の方が良さそう」。2.9 m/s のまま入って、中で止まりかけた車に当たった)
        d('narrow_follow_gain', 0.8)
        # ⑤の手前 (仕切りの先端より東) で止まった車を避けるときは、抜ける側の車線へ参照線を乗り換え (/route/lane_swap)、
        # 1.8 m/s までで抜ける。参照線が北の車線のまま南側を 2.85 m/s で抜け、戻る途中で仕切りの先端に当たった (✎ 2026-09-30)
        d('static_pass_speed_mps', 1.8)
        # ✎ 2026-10-04: 右上の角の出口まで広げた版 (角を曲がるために減速した車を止まった車と取り違える対策) は、fsn で後ろの自車も
        # 箱に入って詰め、さらに止まった車を避けるときの車線の乗り換えが矢印の指示を上書きして矢印の外れが 5 → 10〜15% に増え、
        # 決勝の得点が下がったので戻した (docs/final3_logic_tree.md 13.・16.)
        d('static_lane_swap_boxes', '4.96,4.6,7.8,6.2')
        # ⑤の手前 (static_lane_swap_boxes) で止まった車を避けるのは、これだけ止まったままのときだけ。列の渋滞で一瞬止まった車でも
        # 避けて車線を乗り換え、矢印の外れが夜の約 4 倍になった (✎ 2026-10-01)
        d('static_swap_min_s', 2.0)
        # 向かってくる車を /scan で早く見つける (N5、✎ 2026-10-02)。前方 ±onc_cone で onc_range 以内の最も近い距離が
        # 「自車の速さ + onc_rel」より速く縮む状態が onc_confirm 回続いたら向かってくる車とみなし、onc_hold 秒
        # onc_speed までに落として反対側へ onc_offset 寄せる。局所の地図 (前方 約 2 m) の塊では見つけるのが 0.45 s 前で間に合わなかった
        d('onc_enable', True)
        d('onc_from_fusion', False)       # sensor_fusion の /fusion/oncoming を使う (12/31、A1M8 用。下の「0.35 秒に 6 回」は A1M8 では揃わない)
        d('onc_cone_deg', 12.0)
        d('onc_range_m', 6.0)
        d('onc_rel_mps', 1.0)
        d('onc_confirm', 3)
        d('onc_hold_s', 1.5)
        d('onc_speed_mps', 1.0)
        d('onc_offset_m', 0.4)
        d('onc_window_s', 0.35)           # この間の距離を直線で当てはめる
        d('onc_fit_tol_m', 0.08)          # 当てはめのずれがこれ以内 (同じものが滑らかに近づく)。角で最も近い壁が飛び移るのを除く
        d('onc_rel_max_mps', 3.5)         # 近づく速さの上限 (自車 + これ)。7〜9 m/s は壁の飛び移り
        d('onc_max_yaw_rate', 0.6)        # 曲がっている間は数えない [rad/s]
        d('narrow_follow_boxes', '2.5,4.6,10.4,6.2')
        # 自己位置が疑わしい間 (/fusion/loc_doubt) と、解けてから loc_doubt_hold_s は、速さをこれまでに抑える (0 で無効)
        # ✎ 2026-10-01: 既定は無効 (0)。3 台戦では接触・他の車の隠れで 1 本あたり 34 回立ち、そのたびに急に 1.2 m/s へ落ちて
        # 後ろの車に突っ込まれ、強い追突が夜の 0.18 → 0.75 件/本に増えた
        d('loc_doubt_speed_mps', 0.0)
        d('loc_doubt_hold_s', 0.5)
        # 再位置決めで位置が reloc_stop_jump_m 以上か向きが reloc_stop_yaw_rad 以上飛んだら reloc_stop_s 止まる (✎ 2026-10-02、N4)。
        # 押されて隣の逆向きの車線へずれたとき、再位置決めは 0.25 s で直すが、その後 1 s ほど同じ速さで向きを変えようとして
        # 仕切りの壁に IMU 46〜96 m/s² で当たっていた (夜の 3 台戦 2 件・位置をずらす試験 2 本とも)
        d('reloc_stop_jump_m', 0.5)
        d('reloc_stop_yaw_rad', 0.52)
        d('reloc_stop_s', 0.5)
        d('avoid_closing_window_s', 0.8)
        d('avoid_cte_frac', 0.4)       # 回り込み中の横誤差・方位の重みの倍率
        d('avoid_sigma_steer', 0.16)   # 回り込み中の操舵サンプルの標準偏差
        d('avoid_hold_s', 0.5)         # 障害物が一瞬見えなくなっても回り込みを続ける時間
        d('avoid_follow_margin_m', 0.55)  # 後ろにつくとき、base_link から相手の手前の面まで (車体前端 0.35 + 0.2)
        d('avoid_follow_decel', 3.0)   # 後ろにつくときの速度上限を出す減速度
        d('avoid_confirm_cycles', 3)   # 同じ位置 (弧長 ±0.3 m) に続けて見えたら障害物と認める
        d('avoid_split_max_size_m', 1.4)   # 地図の壁を分けた格子で他車とみなす塊の最大の長辺 (車 2 台ぶん)
        d('avoid_pass_min_s_m', 0.7)   # これより近い障害物には、横にずれていなければ回り込みを始めない (減速を優先)
        d('avoid_switch_cycles', 6)    # 回り込み ⇄ 後ろにつく の切り替えは、この周期数続いてから
        d('avoid_track_hold_s', 1.0)
        d('avoid_return_s', 0.4)
        d('avoid_follow_headway_s', 0.25)
        # ⑤狭い道とその手前: 回り込みを始めると仕切りの先端に当たった (9/27 夜 ゴースト A v10 2 本目)
        # ✎ 2026-09-29: ②坂道 (幅 1.1 m、回り込むと車輪が坂から外れる) も足した。区域は、自車・相手に加えて
        # 参照線の先 (始めるとき avoid_no_pass_ahead_m、回り込み中は avoid_no_pass_abort_m) も見る:
        # 北東の広い所で回り込みを始め、そのまま⑤の入口まで続けて仕切りの先端に 1.9 m/s で当たった
        d('avoid_no_pass_ahead_m', 2.5)
        d('avoid_no_pass_abort_m', 1.5)
        # 回り込みを始めない区域 (動いている車)。⑤と坂道。✎ 2026-10-04: 右上の角の出口まで広げた版 (x 10.2) は強い接触を
        # 1.30 → 0.30 件/本に減らしたが、決勝の得点 (周回 + 矢印 + 駐車) は 1 台あたり 17.79 → 17.21 に下がった
        # (抜けずについていくぶん周回が減る) ので戻した (docs/final3_logic_tree.md 16.)
        d('avoid_no_pass_boxes', '2.5,4.6,7.0,6.2;5.8,2.7,7.2,3.9')   # 後ろにつくときの車間時間 (車間 = margin + これ × 自車速度)       # 回り込みをやめたとき、寄せ先を 0 へ戻すのにかける時間   # 認めた障害物が見えなくなっても、この時間は推定速度で先読みして保つ
        # --- ゴール後の減速と端への寄せ (/behavior/finish_cooldown) ---
        d('finish_offset_m', 0.35)     # 参照線から端側へ寄せる量 (壁項の下限はそのまま効く)
        d('finish_decel_mps2', 1.5)    # 速度上限を下げる減速度 (急ブレーキにしない)
        d('finish_turn_rad', 0.3)      # 前方 2 m でこれ以上曲がるなら、そのカーブの外側へ寄せる
        # --- 入力の鮮度と自己診断 ---
        d('map_timeout_s', 0.5)
        d('ref_timeout_s', 0.5)
        d('solve_p95_limit_ms', 20.0)
        d('neff_min', 1.5)
        d('neff_max_frac', 0.9)
        d('unhealthy_hold_s', 2.0)
        d('predict_path_every', 5)    # 予測軌跡の publish 間引き
        # --- ソルバの重み・平滑 (既定は mppi_core.DEFAULT_PARAMS と同値。
        #     sim/実車の掃引で yaml から上書きできるようにしてある) ---
        for k in self.TUNABLE_CORE:
            d(k, mppi_core.DEFAULT_PARAMS[k])
        # 車体を覆う円の中心 (base_link から前方 [m])。既定は M-05 (0.0, 0.14, 0.28)
        d('disc_centers_m', [float(v) for v in mppi_core.DEFAULT_PARAMS['disc_centers_m']])
        # 出力側の一次平滑 (0 で無効)。steer_out = a·prev + (1−a)·steer
        d('steer_ema_alpha', 0.0)
        # 速度指令の変化の速さの上限 [m/s²] (2026-10-15、0 = 無し)。MPPI の出す速度だけを絞り、ゴール後・車間・
        # 自己位置が疑わしい・再位置決めの上限はこの後でそのまま効かせる (止まる方向の安全側は遅らせない)
        d('v_cmd_rate_up', 0.0)
        d('v_cmd_rate_down', 0.0)

        g = lambda n: self.get_parameter(n).value
        self.core_params = dict(
            n_samples=int(g('n_samples')), n_steps=int(g('n_steps')),
            arc_step_m=float(g('arc_step_m')),
            sigma_steer=float(g('sigma_steer')),
            sigma_speed=float(g('sigma_speed')),
            neff_target_frac=float(g('neff_target_frac')),
            wheelbase_m=float(g('wheelbase_m')),
            max_steer_rad=float(g('max_steer_rad')),
            steer_tau_s=float(g('steer_tau_s')),
            steer_realization=float(g('steer_realization')),
            steer_realization_right=float(g('steer_realization_right')),
            v_max_mps=float(g('v_max')),
        )
        for k in self.TUNABLE_CORE:
            v = g(k)
            self.core_params[k] = int(v) if isinstance(
                mppi_core.DEFAULT_PARAMS[k], int) else float(v)
        self.core_params['disc_centers_m'] = tuple(float(v) for v in g('disc_centers_m'))
        self.steer_ema = float(g('steer_ema_alpha'))
        self.steer_prev = None
        self.v_rate_up = float(g('v_cmd_rate_up'))
        self.v_rate_down = float(g('v_cmd_rate_down'))
        self._v_rl_t = None
        self.N = int(g('n_steps'))
        self.arc_step = float(g('arc_step_m'))
        self.steer_scale = float(g('steer_scale'))
        self.max_steer = float(g('max_steer_rad'))
        self.steer_map = steer_map_from_params(g('steer_map_cmd'), g('steer_map_kappa'))
        if self.steer_map is not None:
            # 舵角の上限は表の端の曲率から左右別に (左の端 1.34・右の端 1.24 のように違う。小さい方にそろえると
            # 左の折り返しで舵を使い切れず膨らんだ: 2026-10-30 sim v2.0)
            Lw = self.core_params['wheelbase_m']
            k_l, k_r = self.steer_map[1][-1], -self.steer_map[1][0]
            self.max_steer = min(self.max_steer, math.atan(k_l * Lw))
            self.core_params['max_steer_rad'] = self.max_steer
            self.core_params['max_steer_rad_right'] = min(float(g('max_steer_rad')), math.atan(k_r * Lw))
            self.get_logger().info(
                f'舵は表で指令に直す ({len(self.steer_map[0])} 点、端の曲率 左 {k_l:.2f}・右 {k_r:.2f} 1/m → 舵角の上限 '
                f'左 {self.max_steer:.3f}・右 {self.core_params["max_steer_rad_right"]:.3f} rad)')
        self.ay = float(g('ay_limit'))
        self.v_max = float(g('v_max'))
        self.v_min = float(g('v_min'))
        self.decel = float(g('decel'))
        self.speed_lead = float(g('speed_lead_s'))
        self.accel_plan = float(g('accel_plan_mps2'))
        self.brake_fc = bool(g('brake_friction_circle'))
        self.use_route_cap = bool(g('use_route_speed_cap'))
        self._v_lead = None
        self.stop_margin = float(g('stop_margin_m'))
        self.ls_on = bool(g('line_sight'))
        self.ls_max = float(g('line_sight_max_m'))
        self.ls_half = float(g('line_sight_half_m'))
        self.ls_mount = tuple(float(g(k)) for k in ('lidar_mount_x_m', 'lidar_mount_y_m', 'lidar_mount_yaw_rad'))
        self.ls_scan = None                 # (点群 (車体座標・測った時), 測った時刻)
        self.ls_sure_t = -1e9               # 最後に「位置は確か」を受けた時刻
        self.ref_far = None                 # (丸めた線 = 速さの計画用, 丸める前 = 見通し用, 時刻)
        self.k_veh = float(g('k_vehicle_1pm'))
        self.k_gamma = float(g('k_feas_gamma'))
        self.run_min = bool(g('horizon_running_min'))
        self.factors = {k: float(g(k)) for k in
                        ('f_low_mu', 'f_high_mu', 'f_rough', 'f_narrow',
                         'f_light', 'f_slope')}
        self.health_floor = float(g('health_speed_floor'))
        self.start_ramp = float(g('start_ramp_s'))
        self.v_start = float(g('v_start'))
        self.gate_off = float(g('gate_offset_m'))
        self.offset_timeout = float(g('offset_timeout_s'))
        self.avoid_enable = bool(g('avoid_enable'))
        self.avoid_pass_gap = float(g('avoid_pass_gap_m'))
        self.avoid_corridor = float(g('avoid_corridor_half_m'))
        self.avoid_cte_frac = float(g('avoid_cte_frac'))
        self.avoid_sigma = float(g('avoid_sigma_steer'))
        self.avoid_hold = float(g('avoid_hold_s'))
        self.avoid_follow_margin = float(g('avoid_follow_margin_m'))
        self.avoid_follow_decel = float(g('avoid_follow_decel'))
        self.grid_sensed = None        # 測距で見えた障害物 (OCC=100)
        self.grid_occ = None           # 障害物すべて (>= 50)
        self.grid_meta = None
        self.avoid_mode = ''           # '' / 'pass' / 'follow'
        self.avoid_side = 0
        self.avoid_offset = 0.0
        self.avoid_until = -1e9
        self.avoid_n = {'pass': 0, 'follow': 0}   # 陽性対照
        self.avoid_confirm = int(g('avoid_confirm_cycles'))
        self.avoid_pass_min_s = float(g('avoid_pass_min_s_m'))
        self.avoid_split_max_size = float(g('avoid_split_max_size_m'))
        self.avoid_pass_straight = float(g('avoid_pass_straight_m'))
        self.avoid_pass_turn = float(g('avoid_pass_turn_rad'))
        self.avoid_pass_speed_frac = float(g('avoid_pass_speed_frac'))
        self.avoid_pass_off_max = float(g('avoid_pass_offset_max_m'))
        self.wide_pass_off = float(g('avoid_wide_pass_offset_m'))
        self.pass_min_closing = float(g('avoid_pass_min_closing_mps'))
        self.static_v = float(g('avoid_static_speed_mps'))
        self.static_hold = float(g('avoid_static_hold_s'))
        self._static_until = 0.0
        def _boxes(txt):
            out = []
            for b in str(txt).split(';'):
                v = [float(t) for t in b.split(',') if t.strip()]
                if len(v) == 4:
                    out.append((min(v[0], v[2]), min(v[1], v[3]), max(v[0], v[2]), max(v[1], v[3])))
            return out
        self.static_no_pass = _boxes(g('avoid_static_no_pass_boxes'))
        self.narrow_follow_gain = float(g('narrow_follow_gain'))
        self.narrow_follow_boxes = _boxes(g('narrow_follow_boxes'))
        self.static_pass_speed = float(g('static_pass_speed_mps'))
        self.static_swap_boxes = _boxes(g('static_lane_swap_boxes'))
        self._static_swap_done = 0.0
        self.static_swap_min = float(g('static_swap_min_s'))
        self.onc_enable = bool(g('onc_enable'))
        self.onc_cone = math.radians(float(g('onc_cone_deg')))
        self.onc_range = float(g('onc_range_m'))
        self.onc_rel = float(g('onc_rel_mps'))
        self.onc_confirm = int(g('onc_confirm'))
        self.onc_hold = float(g('onc_hold_s'))
        self.onc_speed = float(g('onc_speed_mps'))
        self.onc_offset = float(g('onc_offset_m'))
        self.onc_window = float(g('onc_window_s'))
        self.onc_fit_tol = float(g('onc_fit_tol_m'))
        self.onc_rel_max = float(g('onc_rel_max_mps'))
        self.onc_max_yr = float(g('onc_max_yaw_rate'))
        self._onc_hist = deque(maxlen=64)
        self._onc_prev = None            # (時刻, 距離)
        self._onc_n = 0
        self._onc_until = 0.0
        self._onc_side = 1.0
        self._static_since = None
        self.loc_doubt_speed = float(g('loc_doubt_speed_mps'))
        self.loc_doubt_hold = float(g('loc_doubt_hold_s'))
        self._doubt_until = 0.0
        self.reloc_stop_jump = float(g('reloc_stop_jump_m'))
        self.reloc_stop_yaw = float(g('reloc_stop_yaw_rad'))
        self.reloc_stop_s = float(g('reloc_stop_s'))
        self._reloc_stop_until = 0.0
        self.closing_window = float(g('avoid_closing_window_s'))
        self._s_hist = deque(maxlen=64)   # 同じ前の車の (時刻, 車間 s)
        self.wide_pass_boxes = []
        for b in str(g('avoid_wide_pass_boxes')).split(';'):
            v = [float(t) for t in b.split(',')] if b.strip() else []
            if len(v) == 4:
                self.wide_pass_boxes.append((min(v[0], v[2]), min(v[1], v[3]), max(v[0], v[2]), max(v[1], v[3])))
        self.no_pass_ahead = float(g('avoid_no_pass_ahead_m'))
        self.no_pass_abort = float(g('avoid_no_pass_abort_m'))
        # 走行中に変えられる値 (tune.py)。core_params は compute のたびに写しを取るので次の周期から効く
        def _set_v_max(v):
            self.v_max = v
            self.core_params['v_max_mps'] = v
        live_params.attach(self, {
            'v_max': _set_v_max,
            'ay_limit': lambda v: setattr(self, 'ay', v),
            'decel': lambda v: setattr(self, 'decel', v),
            'rollout_a_decel': lambda v: self.core_params.__setitem__('rollout_a_decel', v),
            'rollout_a_accel': lambda v: self.core_params.__setitem__('rollout_a_accel', v),
            'steer_tau_s': lambda v: self.core_params.__setitem__('steer_tau_s', v),
            'delay_comp_s': lambda v: setattr(self, 'delay_comp', max(0.0, min(0.5, v))),
            'steer_realization': lambda v: self.core_params.__setitem__('steer_realization', v),
            'steer_realization_right': lambda v: self.core_params.__setitem__('steer_realization_right', v),
            'w_head': lambda v: self.core_params.__setitem__('w_head', v),
            # ✎ 2026-11-07 夜: 壁コストが立ち上がる余裕 (位置の不確かさの分だけ外へずらす A/B 用)
            'wall_inf_m': lambda v: self.core_params.__setitem__('wall_inf_m', v),
            'w_dsteer': lambda v: self.core_params.__setitem__('w_dsteer', v),
            'v_out_steps': lambda v: self.core_params.__setitem__('v_out_steps', int(max(1, v))),
            'v_cmd_rate_up': lambda v: setattr(self, 'v_rate_up', max(0.0, v)),
            'v_cmd_rate_down': lambda v: setattr(self, 'v_rate_down', max(0.0, v))})
        self._v_ref_now = self.v_max  # 障害物が無いときの目標速度 (compute で入れる)
        self.avoid_switch = int(g('avoid_switch_cycles'))
        self._want_n = 0               # 今の判断と違う判断が続いた周期数
        self.avoid_track_hold = float(g('avoid_track_hold_s'))
        self.avoid_return_s = max(1e-3, float(g('avoid_return_s')))
        self.avoid_follow_headway = float(g('avoid_follow_headway_s'))
        self._pass_exit = None         # (t, 寄せ先) 回り込みをやめた時刻
        self._last_block = None        # (t, 障害物 dict) 最後に認めた障害物
        self._block_n = 0              # 同じ障害物が続けて見えた周期数
        self._obs_track = None         # (t, s) 最寄りの障害物の弧長 (速度推定用)
        self.obs_speed = 0.0
        self._obs_fresh = True
        # 調整用: MPPI_AVOID_DUMP=<path> で毎周期の参照線上の空きを書き出す
        _dump = os.environ.get('MPPI_AVOID_DUMP')
        self._avoid_dump = open(_dump, 'a', buffering=1) if _dump else None
        self._dump_pose = None          # コース座標の自車 (x, y, yaw)。回り込み禁止区域の判定にも使う
        from nav_msgs.msg import Odometry
        def _cb(m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self._dump_pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
            self._yaw_rate = float(m.twist.twist.angular.z)
        self._yaw_rate = 0.0
        self.create_subscription(Odometry, '/fusion/odom', _cb, 10)   # LiDAR で補正した自己位置
        def _cb_doubt(m):
            if m.data:
                if self._now() > self._doubt_until:
                    self.get_logger().info(f"自己位置が疑わしい → {self.loc_doubt_speed:.1f} m/s まで")
                self._doubt_until = self._now() + self.loc_doubt_hold
        self.create_subscription(Bool, '/fusion/loc_doubt', _cb_doubt, 10)
        def _cb_jump(m):
            if len(m.data) >= 2 and (m.data[0] >= self.reloc_stop_jump or abs(m.data[1]) >= self.reloc_stop_yaw):
                self._reloc_stop_until = self._now() + self.reloc_stop_s
                self.get_logger().warn(f"再位置決めで {m.data[0]:.2f} m / {math.degrees(m.data[1]):+.0f} 度 飛んだ → {self.reloc_stop_s:.1f} s 止まる")
        self.create_subscription(Float32MultiArray, '/fusion/reloc_jump', _cb_jump, 10)
        if self.onc_enable and bool(g('onc_from_fusion')):
            self.create_subscription(Float32MultiArray, '/fusion/oncoming', self._cb_oncoming, 10)
        elif self.onc_enable:
            self.create_subscription(LaserScan, '/scan', self._cb_scan_onc,
                                     QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                                history=QoSHistoryPolicy.KEEP_LAST, depth=1))
        # 回り込みを始めない区域 'x0,y0,x1,y1;...' (自車か障害物が入っていれば後ろにつく)
        self.no_pass_boxes = []
        for b in str(g('avoid_no_pass_boxes')).split(';'):
            v = [float(t) for t in b.split(',') if t.strip()]
            if len(v) == 4:
                self.no_pass_boxes.append((min(v[0], v[2]), min(v[1], v[3]), max(v[0], v[2]), max(v[1], v[3])))
        self.obs_speed_slow = 0.0      # 回り込みの判定用 (上げ下げとも 0.3 の平滑)
        self.finish_off = float(g('finish_offset_m'))
        self.finish_decel = float(g('finish_decel_mps2'))
        self.finish_turn = float(g('finish_turn_rad'))
        self.map_timeout = float(g('map_timeout_s'))
        self.ref_timeout = float(g('ref_timeout_s'))
        self.p95_limit = float(g('solve_p95_limit_ms'))
        self.neff_min = float(g('neff_min'))
        self.neff_max = float(g('neff_max_frac')) * self.core_params['n_samples']
        self.unhealthy_hold = float(g('unhealthy_hold_s'))
        self.pred_every = int(g('predict_path_every'))
        self.seed_base = int(g('seed_base'))

        # 状態
        self.sdf = None
        self.t_map = 0.0
        self.ref = None                # [(x, y), ...] 車体座標
        self.t_ref = 0.0
        self.route_status = None
        self.fusion = None
        self.surface = None
        self.zone = None
        self.opponent = None
        self.t_opp = 0.0
        self.gate_dir = 0
        self.overtake_offset = 0.0
        self.t_overtake = 0.0
        self.finish_req = 0            # BT が要求した寄せる側 (+1 左 / -1 右 / 0 自動)
        self.t_finish = -1e9           # /behavior/finish_cooldown の最終受信時刻
        self.finish = None             # ゴール後モード中: dict(side, v0, t0)
        self.v_cmd_prev = 0.0          # 直前に出した速度指令 (ゴール後の減速の出発点)
        self.u_nom = None
        self.speed_est = 0.0
        self.steer_est = 0.0           # 実舵角の推定 (指令の一次遅れ模型)
        self.delay_comp = max(0.0, float(g('delay_comp_s')))
        self.cmd_hist = deque(maxlen=60)   # (時刻, 実現率を掛けた舵の指令) むだ時間の補償用
        self.cycle = 0
        self.solve_ms = deque(maxlen=90)
        self.neff_bad = 0
        self.unhealthy_until = 0.0
        self.activate_time = None

        self.create_subscription(OccupancyGrid, '/fusion/local_map',
                                 self.cb_map, 1)
        self.create_subscription(Path, '/route/reference', self.cb_ref, 1)
        if self.ls_on:
            self.pub_line = self.create_publisher(Float32, '/mppi/line_ahead', 1)      # cmd_arbiter の front_line_limit 用
            self.create_subscription(LaserScan, '/scan', self._cb_scan_line,
                                     QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                                history=QoSHistoryPolicy.KEEP_LAST, depth=1))
            self.create_subscription(Bool, '/fusion/pose_sure', self._cb_pose_sure, 10)
            self.create_subscription(Path, '/route/reference_far', self._cb_ref_far, 1)
        self.create_subscription(PlanStatus, '/route/status',
                                 self.cb_route_status, 10)
        self.create_subscription(FusionState, '/fusion/state',
                                 self.cb_fusion, 10)
        self.create_subscription(SurfaceState, '/surface_state',
                                 self.cb_surface, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_subscription(OpponentInfo, '/opponent_info',
                                 self.cb_opp, 10)
        self.create_subscription(Int8, '/behavior/gate_direction',
                                 self.cb_gate, 10)
        self.create_subscription(Float32, '/overtake/offset',
                                 self.cb_overtake, 10)
        self.create_subscription(Float32, '/behavior/finish_cooldown',
                                 self.cb_finish, 10)

        self.pub_health = self.create_publisher(Bool, '/mppi/healthy', 10)
        # 他の車の後ろについているか [後ろにつく 1/0, 前の車の推定速度 m/s, 車間 s m] (✎ 2026-09-28)。
        # BT が「前の車を待っている」のをスタックと取り違えないため、と、狭い道で前の車が止まったままの
        # ときにもう一方の車線へ入り直すため。変わったときと 0.1 s ごと
        self.pub_follow = self.create_publisher(Float32MultiArray, '/mppi/follow_state', 10)
        self.pub_lane_swap = self.create_publisher(Int8, '/route/lane_swap', 10)
        self._follow_pub_t = 0.0
        self._follow_last = None
        self.pub_diag = self.create_publisher(Float32MultiArray,
                                              '/mppi/diag', 10)
        self.pub_pred = self.create_publisher(Path, '/mppi/predicted_path', 1)
        self.create_timer(0.2, self._tick_health)

        self.get_logger().info(
            "MppiController started (K=%d N=%d arc=%.2fm arc2=%.2fm n1=%d)"
            % (self.core_params['n_samples'], self.N, self.arc_step,
               self.core_params['arc_step2_m'], int(self.core_params['n_steps1'])))

    # -----------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _fresh(self, header, max_age):
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        now = self._now()
        if t <= 0.0:
            return now
        if (now - t) > max_age:
            return None
        return min(t, now)

    def cb_map(self, msg: OccupancyGrid):
        t = self._fresh(msg.header, self.map_timeout)
        if t is None:
            return
        w, h = msg.info.width, msg.info.height
        data = np.asarray(msg.data, np.int8).reshape(h, w).T     # (nx, ny)
        free = np.ones((w, h), np.uint8)
        free[data >= 50] = 0
        pad = np.zeros((w + 2, h + 2), np.uint8)
        pad[1:-1, 1:-1] = free
        dist = cv2.distanceTransform(pad, cv2.DIST_L2, 3)[1:-1, 1:-1]
        self.sdf = dict(dist=np.asarray(dist, np.float64)
                        * msg.info.resolution,
                        x0=msg.info.origin.position.x,
                        y0=msg.info.origin.position.y,
                        res=msg.info.resolution)
        if self.avoid_enable:
            # 障害物の取り出し用: 測距で見えた物 (100) と障害物すべて (>=50)。
            # 進入回避領域の境界・コリドーの壁・前方超音波 (99) は位置が確かで
            # ないので、障害物の候補にはしない (壁と同じくコストには効く)
            self.grid_sensed = (data == 100)
            self.grid_occ = (data >= 50)
            # 融合ノードが地図の壁の点を 98 に分けた (自己位置が確かな) 周期か
            self.grid_map_split = bool(np.any(data == 98))
            if self.grid_map_split:
                # 横の空きは LiDAR の点 (100) と地図の壁 (98) で測る。超音波 (±10° に広げて塗る)・ToF の点 (99) は
                # 止まった車のすぐ横を埋め、空きが周期ごとに 0 ⇄ 0.6 m とちらついて回り込みを始められず、⑤の手前で
                # 入り直しをくり返した (sn safe 58 → 137 s、✎ 2026-10-02)
                self.grid_occ = (data == 100) | (data == 98)
            self.grid_meta = (msg.info.origin.position.x,
                              msg.info.origin.position.y, msg.info.resolution)
        self.t_map = t

    def _ref_points(self, msg: Path):
        """参照線の (丸めた点列, 元の点列, 時刻)。古い・短いものは None。"""
        t = self._fresh(msg.header, self.ref_timeout)
        if t is None or len(msg.poses) < 2:
            return None
        pts = np.asarray([(p.pose.position.x, p.pose.position.y)
                          for p in msg.poses])
        # プレビューの折れ点 (八角コーナーの曲率スパイク |k| > k_vehicle) を
        # 車が実際に描ける線に丸める。単体ハーネスで cte p95 0.39 → 0.16。
        half = 2
        sm = np.empty_like(pts)
        for i in range(len(pts)):
            lo, hi = max(0, i - half), min(len(pts), i + half + 1)
            sm[i] = pts[lo:hi].mean(axis=0)
        return sm, pts, t

    def cb_ref(self, msg: Path):
        r = self._ref_points(msg)
        if r is not None:
            self.ref, _, self.t_ref = r

    def _cb_ref_far(self, msg: Path):
        self.ref_far = self._ref_points(msg) or self.ref_far

    def _cb_pose_sure(self, msg: Bool):
        self.ls_sure_t = self._now() if msg.data else -1e9

    def _cb_scan_line(self, msg: LaserScan):
        t = self._fresh(msg.header, 0.3)
        if t is None:
            return
        r = np.asarray(msg.ranges, float)
        k = max(1, int(round(math.radians(0.5) / msg.angle_increment))) if msg.angle_increment > 0.0 else 1
        r = r[::k]
        a = msg.angle_min + np.arange(r.size) * k * msg.angle_increment + self.ls_mount[2]
        ok = np.isfinite(r) & (r > max(0.05, msg.range_min)) & (r < min(msg.range_max - 1e-3, self.ls_max + 0.5))
        self.ls_scan = (np.stack([self.ls_mount[0] + r[ok] * np.cos(a[ok]),
                                  self.ls_mount[1] + r[ok] * np.sin(a[ok])], axis=1), t)

    def _line_ahead(self, now):
        """参照線に沿った見通し [m]。使えないとき (位置が怪しい・スキャンが古い) は None。"""
        if (not self.ls_on or now - self.ls_sure_t > 0.3 or self.ls_scan is None or self.ref_far is None
                or now - self.ls_scan[1] > 0.3 or now - self.ref_far[2] > self.ref_timeout):
            return None
        _, line, t_ref = self.ref_far
        # 点を参照線を作った時刻の車体座標へそろえて測り、それから今までに進んだぶんを引く
        pts = shift_points(self.ls_scan[0], self.speed_est, self._yaw_rate, t_ref - self.ls_scan[1])
        d = line_sight(line, pts, half_m=self.ls_half, max_m=self.ls_max)
        return max(0.0, d - max(0.0, self.speed_est) * (now - t_ref))

    def cb_route_status(self, msg: PlanStatus):
        self.route_status = msg

    def cb_fusion(self, msg: FusionState):
        self.fusion = msg
        self.speed_est = float(msg.speed_mps)

    def cb_surface(self, msg: SurfaceState):
        self.surface = msg

    def cb_zone(self, msg: ZoneState):
        self.zone = msg

    def cb_opp(self, msg: OpponentInfo):
        self.opponent = msg
        self.t_opp = self._now()

    def cb_gate(self, msg: Int8):
        self.gate_dir = int(msg.data)

    def cb_overtake(self, msg: Float32):
        self.overtake_offset = float(msg.data)
        self.t_overtake = self._now()

    def cb_finish(self, msg: Float32):
        self.finish_req = int(round(msg.data))
        self.t_finish = self._now()

    def on_activate(self):
        self.activate_time = self.get_clock().now()
        self.u_nom = None
        self.steer_prev = None
        self.cmd_hist.clear()

    # =================================================================
    def compute(self):
        now = self._now()
        if not self._inputs_ok(now):
            return None

        ref = [tuple(p) for p in self.ref]
        ahead = self._line_ahead(now)
        if ahead is not None:
            self.pub_line.publish(Float32(data=float(ahead)))
        # 遠くまで見て速く走るときは、その先の曲がりまでの減速も同じ長さの線で計画する
        v_tgt = self._speed_targets(ref if ahead is None else self.ref_far[0], ahead)
        offset, corridor = self._intent(now)
        v_fin = self._finish_cap(now)
        if v_fin is not None:
            # 地平はソルバが解ける速さ (v_min) より下げない。実際の指令は下で v_fin に絞る
            v_tgt = np.minimum(v_tgt, max(v_fin, self.v_min))
            offset = self.finish['side'] * self.finish_off
            corridor = mppi_core.DEFAULT_PARAMS['corridor_half_m'] + abs(offset)
        rivals = self._rivals(now)

        params = dict(self.core_params)
        if corridor is not None:
            params['corridor_half_m'] = corridor
        self._v_follow_now = None
        if self.avoid_enable:
            self._v_ref_now = getattr(self, '_v_plan', self.v_max)
            obs_rivals, v_follow, pas = self._path_obstacles(now, ref)
            self._v_follow_now = v_follow
            if obs_rivals:
                rivals = (rivals or []) + obs_rivals
            if v_follow is not None:
                v_tgt = np.minimum(v_tgt, max(v_follow, 0.0))
                if v_fin is not None:
                    # ゴール後も前の障害物 (止まった他車) の手前で止まる。
                    # 以前はゴール後モードで障害物を見ておらず、止まった相手に追突した
                    v_fin = min(v_fin, max(v_follow, 0.0))
            if pas is not None and v_fin is None:
                # 回り込み: 仮想の帯と参照線への引き戻しを緩め、空きの大きい側へ寄せる。
                # 障害物はカプセルのコスト、壁は SDF の壁項が守る
                params['corridor_half_m'] = max(params.get('corridor_half_m', 0.0),
                                                self.avoid_corridor, abs(pas) + 0.15)
                params['w_cte'] = mppi_core.DEFAULT_PARAMS['w_cte'] * self.avoid_cte_frac
                params['w_head'] = mppi_core.DEFAULT_PARAMS['w_head'] * self.avoid_cte_frac
                params['sigma_steer'] = max(params['sigma_steer'], self.avoid_sigma)
                offset = pas
            elif (v_fin is None and self._pass_exit is not None
                  and now - self._pass_exit[0] < self.avoid_return_s and not offset):
                # 回り込みをやめた直後は、寄せ先と重みを avoid_return_s かけて戻す。
                # 一気に戻すと大きく切り返し、相手の線を越えて反対側の仕切りに当たった
                # (9/27 夜 ゴースト A v6、下の直線 (5.85, 1.64))
                a = 1.0 - (now - self._pass_exit[0]) / self.avoid_return_s
                offset = a * self._pass_exit[1]
                params['corridor_half_m'] = max(params.get('corridor_half_m', 0.0),
                                                mppi_core.DEFAULT_PARAMS['corridor_half_m']
                                                + abs(offset))
                # 重みは通常のまま (弱めたまま戻すと内側に残ったままヘアピンに入り、
                # 2.97 m/s で奥の壁に当たった。9/27 夜 ゴースト A v7)。寄せ先だけを戻す

        t0 = time.perf_counter()
        state = self._delay_state(now) if self.delay_comp > 0.0 else (self.steer_est, self.speed_est)
        res = mppi_core.solve(state, ref,
                              self.sdf, params=params, u_nom=self.u_nom,
                              rivals=rivals, lateral_offset=offset,
                              v_target=v_tgt,
                              seed=self.seed_base + self.cycle)
        ms = (time.perf_counter() - t0) * 1e3
        self.solve_ms.append(ms)
        self.cycle += 1
        if res is None:
            return None

        self.u_nom = res.u_nom
        # 実舵角の推定を 1 周期進める (次周期の初期状態)
        dt = 1.0 / 30.0
        _rr = self.core_params['steer_realization_right']
        tgt = (_rr if (res.steer_rad < 0.0 and _rr >= 0.0) else self.core_params['steer_realization']) * res.steer_rad
        if self.delay_comp > 0.0:
            # むだ時間の補償: いま車に効いているのは delay_comp 前の指令
            old = [g for (t, g) in self.cmd_hist if t <= now - self.delay_comp]
            self.cmd_hist.append((now, tgt))
            tgt = old[-1] if old else self.steer_est
        self.steer_est += (tgt - self.steer_est) * min(
            1.0, dt / max(1e-3, self.core_params['steer_tau_s']))

        # N_eff 異常の監視 (≈1: 最良1本だけ / ≈K: 舵が潰れている)
        if res.n_eff < self.neff_min or res.n_eff > self.neff_max:
            self.neff_bad += 1
        else:
            self.neff_bad = 0
        if self.neff_bad > 15:
            self.unhealthy_until = now + self.unhealthy_hold
            self.get_logger().warn(
                f"N_eff anomaly ({res.n_eff:.1f}) → fallback")

        self._publish_diag(res, ms)
        if self.pred_every > 0 and self.cycle % self.pred_every == 0:
            self._publish_pred(res)

        v = float(res.speed_mps)
        # 前の周期から 0.3 s 以上空いた (選ばれ直した・止まっていた) ときは絞らない (古い指令に縛られないため)
        if (self.v_rate_up > 0.0 or self.v_rate_down > 0.0) and self._v_rl_t is not None and now - self._v_rl_t < 0.3:
            dt_rl = max(1e-3, now - self._v_rl_t)
            vp = max(0.0, self.v_cmd_prev)
            if self.v_rate_up > 0.0:
                v = min(v, vp + self.v_rate_up * dt_rl)
            if self.v_rate_down > 0.0:
                v = max(v, vp - self.v_rate_down * dt_rl)
        self._v_rl_t = now
        if self._v_lead is not None:
            v = min(v, self._v_lead)
        if self.activate_time is not None:
            t = (self.get_clock().now()
                 - self.activate_time).nanoseconds * 1e-9
            if t < self.start_ramp:
                v = min(v, self.v_start
                        + max(0.0, v - self.v_start) * (t / self.start_ramp))
        reloc_stop = False
        if v_fin is not None:
            v = min(v, v_fin)          # ゴール後は 0 まで下げてよい (v_min の下限を外す)
        else:
            v = max(self.v_min, v)
            # 他の車の後ろについているときは v_min の下限を外して車間の上限まで下げる (止まってよい)。
            # ✎ 2026-09-28: 上限は地平の目標にしか効いておらず、指令は v_min 0.35 m/s で押し上げられて、
            # ⑤で止まった車に 0.28〜0.35 m/s で押し当て続けていた
            vf = getattr(self, '_v_follow_now', None)
            if vf is not None:
                v = min(v, max(0.0, vf))
            if self.loc_doubt_speed > 0.0 and self._now() < self._doubt_until:
                v = min(v, self.loc_doubt_speed)
            # ✎ 2026-10-29: 再位置決めの停止は舵を 0 にしていた → ヘアピンの入口で 0.5 s まっすぐ流れて壁へ。
            # 舵は直した位置から解いた値のまま出す (下で brake と一緒に返す)
            reloc_stop = self._now() < self._reloc_stop_until
            if self._now() < self._onc_until:
                v = min(v, self.onc_speed)
        self.v_cmd_prev = v
        steer = float(res.steer_rad)
        if self.steer_ema > 0.0:
            if self.steer_prev is None:
                self.steer_prev = steer
            steer = self.steer_ema * self.steer_prev + (1.0 - self.steer_ema) * steer
            self.steer_prev = steer
        steer_norm = steer_to_norm(steer, self.steer_scale, self.steer_map, self.core_params['wheelbase_m'])
        if reloc_stop:
            return make_cmd(speed_mps=0.0, steer_norm=steer_norm, brake=True)
        return make_cmd(speed_mps=v, steer_norm=steer_norm)

    def _delay_state(self, now):
        """むだ時間の補償: まだ効いていない直近の指令で、舵 (一次遅れ) と姿勢を delay_comp 先へ進める。
        戻り値は mppi_core.solve の state (steer, v, x0, y0, psi0)。参照線・SDF は車体座標のまま。"""
        dt = 1.0 / 30.0
        n = max(1, int(round(self.delay_comp / dt)))
        pend = [g for (t, g) in self.cmd_hist if t > now - self.delay_comp][-n:]
        pend = [pend[0] if pend else self.steer_est] * (n - len(pend)) + pend
        tau = max(1e-3, self.core_params['steer_tau_s'])
        L = self.core_params['wheelbase_m']
        v = max(0.0, self.speed_est)
        s, x, y, psi = self.steer_est, 0.0, 0.0, 0.0
        for g in pend:
            s += (g - s) * min(1.0, dt / tau)
            psi += v * math.tan(s) / L * dt
            x += v * math.cos(psi) * dt
            y += v * math.sin(psi) * dt
        return (s, self.speed_est, x, y, psi)

    # -----------------------------------------------------------------
    def _inputs_ok(self, now):
        if self.sdf is None or (now - self.t_map) > self.map_timeout:
            return False
        if self.ref is None or (now - self.t_ref) > self.ref_timeout:
            return False
        if self.route_status is None or not self.route_status.valid:
            return False
        return True

    def _speed_targets(self, ref, line_ahead=None):
        """
        地平の目標速度 (N,)。摩擦円 + 実現可能性 + free_ahead + 路面。

        参照プレビューの各点の曲率から v_k を出し、後ろ向き制動パスと
        「現在位置からの区間最小 (running min)」で並べる。区間最小に
        するのは、コーナーで s が進まない間に加速目標が入るのを防ぐため
        (単体ハーネスでロストの決定打だった)。
        """
        p = np.asarray(ref)
        seg = np.diff(p, axis=0)
        L = np.hypot(seg[:, 0], seg[:, 1])
        ang = np.arctan2(seg[:, 1], seg[:, 0])
        dth = np.diff(ang)
        dth = np.arctan2(np.sin(dth), np.cos(dth))
        ds = 0.5 * (L[1:] + L[:-1])
        k = np.abs(dth / np.maximum(0.05, ds))          # 各中間点の曲率

        vk = np.full(len(k), self.v_max)
        nz = k > 1e-3
        vk[nz] = np.minimum(vk[nz], np.sqrt(self.ay / k[nz]))
        if self.k_gamma > 0.0:
            over = k > self.k_veh
            vk[over] *= (self.k_veh / k[over]) ** self.k_gamma  # 実現可能性
        # 後ろ向き制動パス (プレビュー範囲)
        for i in range(len(vk) - 2, -1, -1):
            dec = self.decel
            if self.brake_fc:
                lat = min(1.0, vk[i + 1] ** 2 * k[i + 1] / max(1e-3, self.ay))
                dec = self.decel * math.sqrt(max(0.1, 1.0 - lat * lat))
            vk[i] = min(vk[i], math.sqrt(vk[i + 1] ** 2
                                         + 2.0 * dec * ds[i]))
        # free_ahead: 前方の空きに対して止まれる速度 (他車・壁の統合値)
        v_free = self.v_max
        if self.fusion is not None:
            ahead = self.fusion.free_ahead_m if line_ahead is None else line_ahead
            d = max(0.0, ahead - self.stop_margin)
            v_free = math.sqrt(2.0 * self.decel * d) if d > 0.02 else 0.0

        if (self.use_route_cap and self.route_status is not None
                and self.route_status.target_speed_mps > 0.0):
            v_free = min(v_free, float(self.route_status.target_speed_mps))
        f = self._speed_factor()
        # 回り込みの判定用の「障害物が無いときの目標速度」: free_ahead は前の車そのもので
        # 縮むので入れない (入れると相手に合わせた速度と比べることになり、ゴースト A で
        # 目標 0.6 m/s に対し相手 1.6 m/s のような比較になって一度も抜きに行かなかった)
        v_plan = float(np.min(vk[:5])) if len(vk) else self.v_max
        if (self.use_route_cap and self.route_status is not None
                and self.route_status.target_speed_mps > 0.0):
            v_plan = min(v_plan, float(self.route_status.target_speed_mps))
        self._v_plan = v_plan * f
        arc = np.concatenate([[0.0], np.cumsum(L)])     # 参照点の弧長
        arc_mid = arc[1:-1]
        if self.speed_lead > 0.0 and len(vk):
            reach = max(self.speed_est, 0.0) * self.speed_lead
            j = max(1, int(np.searchsorted(arc_mid, reach)) + 1)
            v_cap = float(np.min(vk[:j]))
            if self.accel_plan > 0.0:
                # 加速側の摩擦円: 今の横加速度で残る縦の余力 a_x だけ、遅れ時間ぶん先の速度まで許す
                # (距離の窓で前向きに積むと、低速で窓が縮んで現在速度に張り付く。9/26 に踏んだ)
                v0 = max(self.speed_est, 0.0)
                # 曲率は窓の中央値 (参照点のノイズで最大値が跳ねると余力 0 と誤って張り付く)
                k0 = float(np.median(k[:j])) if j > 0 else 0.0
                lat = min(1.0, v0 * v0 * k0 / max(1e-3, self.ay))
                a_x = max(1.0, self.accel_plan * math.sqrt(max(0.0, 1.0 - lat * lat)))
                v_cap = min(v_cap, max(v0 + a_x * max(self.speed_lead, 0.5), self.v_start))
            self._v_lead = min(v_cap, v_free) * f
        else:
            self._v_lead = None
        out = np.empty(self.N)
        vmin = float(vk[0]) if len(vk) else self.v_max
        # 二段の刻みなら地平の弧長は先頭 n_steps1 歩まで arc_step、以降 arc_step2 (ソルバと同じ)
        n1 = int(self.core_params['n_steps1']) if (self.core_params['arc_step2_m'] > 0.0
                                                    and int(self.core_params['n_steps1']) > 0) else self.N
        s_n = 0.0
        for n in range(self.N):
            s_n += self.arc_step if n < n1 else float(self.core_params['arc_step2_m'])
            i = int(np.searchsorted(arc_mid, s_n))
            v_here = float(vk[min(i, len(vk) - 1)]) if len(vk) else self.v_max
            if self.run_min:
                vmin = min(vmin, v_here)
                out[n] = vmin
            else:
                out[n] = v_here
        self._vdiag = (float(out[0]), float(np.min(out)), float(v_free), float(f))
        return np.minimum(out, v_free) * f

    def _speed_factor(self):
        f = 1.0
        if self.surface is not None:
            if self.surface.surface == SurfaceState.SURF_LOW_MU:
                f *= self.factors['f_low_mu']
            elif self.surface.surface == SurfaceState.SURF_HIGH_MU:
                f *= self.factors['f_high_mu']
            elif self.surface.surface == SurfaceState.SURF_ROUGH:
                f *= self.factors['f_rough']
        if self.zone is not None:
            if self.zone.zone == ZoneState.ZONE_NARROW:
                f *= self.factors['f_narrow']
            elif self.zone.zone == ZoneState.ZONE_LIGHT_DISTURB:
                f *= self.factors['f_light']
            elif self.zone.zone == ZoneState.ZONE_SLOPE:
                f *= self.factors['f_slope']
        if self.fusion is not None:
            health = max(0.0, min(1.0, self.fusion.data_health))
            f *= max(self.health_floor, health)
        return f

    def _path_obstacles(self, now, ref):
        """参照線の近くの障害物 → (カプセル, 後ろにつく速度上限 or None, 回り込みの横オフセット or None)。"""
        if self.grid_sensed is None:
            return [], None, None
        x0, y0, res = self.grid_meta
        split = getattr(self, 'grid_map_split', False)
        prm = dict(pass_gap_m=self.avoid_pass_gap, drop_edge=not split)
        if split:
            # 地図の壁の点を分けた周期は、残った大きな塊は壁ではなく固まった車。止まった 2 台 (0.36 m 離れ) が 1 つの
            # 塊になり「長い塊 = 壁」として落ち、後ろから 2.8 m/s で追突した (val7、✎ 2026-10-02)。2 台ぶんまで、一直線でなければ認める
            prm['large_max_size_m'] = self.avoid_split_max_size
        core = dict(prm, core_lat_m=0.20, join_m=0.05)   # 参照線の中央の帯だけ・壁とつなげない
        if self.zone is not None and self.zone.zone == ZoneState.ZONE_NARROW:
            obs = mppi_core.path_obstacles(self.grid_sensed, self.grid_occ,
                                           x0, y0, res, ref, params=core)
        else:
            obs = mppi_core.path_obstacles(self.grid_sensed, self.grid_occ,
                                           x0, y0, res, ref, params=prm)
            if not any(o['blocking'] for o in obs):
                # 相手が先に⑤ (や壁際) にいると、太らせた点が壁とつながって見えず、
                # 自車が⑤に入った瞬間に 0.33 m で初めて見えて擦った (9/27 夜 ゴースト A v9)。
                # 参照線は全周で壁から 0.30 m 以上離してあるので、中央の帯に壁は入らない
                obs = mppi_core.path_obstacles(self.grid_sensed, self.grid_occ,
                                               x0, y0, res, ref, params=core) or obs
        # 最寄りの「進路をふさぐ」障害物の速度を、弧長の変化から推定する
        # (自車の速度 + 車間の変化率)。相手の真の速度は使わない
        block = next((o for o in obs if o['blocking']), None)
        # 遠方のまばらな壁の点は周期ごとにちらつく。同じ位置に続けて見えた物だけ認める
        if block is not None and self._obs_track is not None \
                and abs(block['s'] - self._obs_track[1]) < 0.3:
            self._block_n += 1
        else:
            # 見えない周期は 0 に戻さず 1 つ減らす (✎ 2026-09-28)。⑤の手前で車線へ寄せている最中は、止まった
            # 車が 1 周期ごとに見える・見えないをくり返し、続けて見えた回数が毎回 0 に戻るので、見失ったときに
            # つなぐ (_last_block) 対象にならず、見えない周期ごとに上限が外れて止まりきれずにぶつかった
            self._block_n = 1 if block is not None else max(0, self._block_n - 1)
        # 一瞬見失っても推定は捨てない (avoid_track_hold 秒まで)。以前は見失うたびに
        # 0 から出直し、EMA で戻る前にまた見失うので v_obs が 1.0〜1.3 m/s (相手の実速度
        # 約 2.4) に張りつき、必要以上に減速して離されていた (ゴースト対戦 A 4 本目)
        if self._obs_track is not None and now - self._obs_track[0] > self.avoid_track_hold:
            self._obs_track = None
            self._obs_fresh = True
            self._s_hist.clear()
        if block is not None:
            if self._obs_track is not None and now > self._obs_track[0]:
                dt = now - self._obs_track[0]
                ds = block['s'] - self._obs_track[1]
                # 同じ相手か: 推定速度で先読みした位置から 0.5 m 以内
                same = abs(ds - (self.obs_speed - self.speed_est) * dt) < 0.5
                if not same:
                    self._s_hist.clear()
                if same:
                    # 上側の外れ値 (差分のちらつきで 5 m/s 級が出た) は自車 +1.5 m/s で頭打ち
                    v = min(max(0.0, self.speed_est + ds / dt), self.speed_est + 1.5)
                    if self._obs_fresh:
                        # 初回は差分そのまま (0 から立ち上げない)。ただし自車の速さまで: 見え始めた車体の範囲が
                        # 広がると車間が大きく変わり、止まっている車でも 2.4〜3.0 m/s と出た。前の車が自車より
                        # 速いなら追いつかないので、低めに見積もっても危なくない
                        v = min(v, max(0.0, self.speed_est))
                        self.obs_speed = v
                        self.obs_speed_slow = v
                        self._obs_fresh = False
                    else:
                        self.obs_speed_slow += 0.3 * (v - self.obs_speed_slow)
                        # 下げる向きは速く追う: 前の車がゴールで止まったとき推定が遅れ、
                        # 2.1 m/s のまま追突した (9/27 夜 ゴースト A v2)
                        k = 0.7 if v < self.obs_speed else 0.3
                        self.obs_speed += k * (v - self.obs_speed)
            elif self._obs_track is None:
                self.obs_speed = 0.0                # 差分が取れるまでは止まっている扱い (安全側)
                self.obs_speed_slow = self._v_ref_now   # 回り込みの判定では「遅い」と見なさない
                self._obs_fresh = True
            self._obs_track = (now, block['s'])
            self._s_hist.append((now, block['s']))
        if self._block_n < self.avoid_confirm:
            block = None
        if block is not None:
            if self._block_n >= 2 * self.avoid_confirm:
                # 見失ったときに保つのは、しっかり見えていた (6 周期以上) 障害物だけ。
                # 3 周期だけ見えた遠方のちらつきを 1 s 保つと、単独走行で誤って回り込んだ
                self._last_block = (now, dict(block))
        elif self._last_block is not None:
            # 見失った: 壁の近くに寄った相手は、太らせた点が壁とつながって
            # 「長い塊 = 壁」として落ちる。見失った直後に参照線へ戻ると相手に
            # 当たった (ゴースト対戦 A 2 本目)。推定速度で先読みして保つ
            t0, b0 = self._last_block
            dt = now - t0
            ds = (self.obs_speed - self.speed_est) * dt   # 自車から見た相対の前進
            if dt > self.avoid_track_hold or b0['s'] + ds < -0.5:
                self._last_block = None
            else:
                block = dict(b0)
                block['s'] = b0['s'] + ds
                ang = b0['yaw']
                block['x'] = b0['x'] + ds * math.cos(ang)
                block['y'] = b0['y'] + ds * math.sin(ang)
        caps = []
        # 参照線をふさいでいない塊 (壁のかけらを含む) は壁項に任せ、認めた障害物だけをカプセルにする。
        # 後ろにつくときはカプセルを入れない: 反発 (表面から 0.365 m) が真後ろの車を横へ
        # 押し出し、コーナーで壁に当てた (ゴースト対戦 A、左上の角)。車間は速度上限で保つ
        for o in ([block] if block is not None else []):
            v = self.obs_speed                             # 車体座標の速度 (障害物の向きに沿って)
            caps.append(dict(x=o['x'], y=o['y'], yaw=o['yaw'],
                             vx=v * math.cos(o['yaw']), vy=v * math.sin(o['yaw']),
                             half_len=o['half_len'], radius=o['radius']))

        mode, v_follow, off = '', None, None
        if block is not None:
            narrow = (self.zone is not None and self.zone.zone == ZoneState.ZONE_NARROW)
            # 速く追う見積もりとゆっくり追う見積もりの両方が遅く、しっかり見えているときだけ (遅い車 (1.2 m/s) の見積もりが一瞬
            # 0.3 を切っただけで止まった車とみなし、条件を外した回り込みを 7 回始めて当たった)
            # 回り込み中は 3 周期見えていれば延ばす: 下がって見失ったあと数え直しの間 (6 周期に満たない) に保持 (1.5 s) が切れ、
            # 回り込みを始めた 0.07 s 後に打ち切って後ろにつく → 行き詰まり、をくり返していた (fsn、✎ 2026-10-04)
            need_n = self.avoid_confirm if self.avoid_mode == 'pass' else 2 * self.avoid_confirm
            if (abs(self.obs_speed) < self.static_v and self.obs_speed_slow < self.static_v
                    and self._block_n >= need_n):
                self._static_until = now + self.static_hold
            static = now < self._static_until and not self._in_boxes(self.static_no_pass, block)
            if static:
                self._static_lost = None
                if self._static_since is None:
                    self._static_since = now
            else:
                # 0.5 s 未満の途切れでは止まった時刻をやり直さない (やり直すと⑤の手前の 2 s の条件にまた掛かる)
                if getattr(self, '_static_lost', None) is None:
                    self._static_lost = now
                elif now - self._static_lost > 0.5:
                    self._static_since = None
            if static and self._in_boxes(self.static_swap_boxes, None) and now - self._static_since < self.static_swap_min:
                static = False                      # ⑤の手前では 2 s 止まったままになるまで待つ (列の渋滞と見分ける)
            # 空きの見積もりは周期ごとにちらつく。いま回り込み中の側は条件を緩めて続ける
            need = {1: self.avoid_pass_gap, -1: self.avoid_pass_gap}
            if self.avoid_mode == 'pass':
                need[self.avoid_side] = 0.7 * self.avoid_pass_gap
            sides = [(g, sd) for g, sd in ((block['gap_left'], 1), (block['gap_right'], -1))
                     if g >= need[sd]]
            # 近すぎて、まだ横にずれていない (参照線上に重なっている) なら、回り込みを始めず減速
            overlap = block['lat_lo'] < 0.12 and block['lat_hi'] > -0.12
            if self.avoid_mode != 'pass' and block['s'] < self.avoid_pass_min_s and overlap:
                sides = []
            if self.avoid_mode != 'pass' and not static and not self._pass_worth(ref, block):
                sides = []
            # 回り込みの途中でも、まだ並んでいない (相手が 0.2 m より前) のに前方が
            # 曲がり始めたら、すぐ後ろにつくへ戻す。コリドーを広げたまま角に入り、
            # 左上の角の外壁に当たった (ゴースト対戦 A 3 本目、2 回とも回り込み中)
            # ⑦でこぼこ道の区間でも、曲がり始めたら回り込むのはカーブの内側からだけ。外側へ 0.6 m 寄せたまま
            # 左下の角に入り、西の外壁に 2.6 m/s で当たった (✎ 2026-09-29、MPPI 2 台の 3 台 attack)
            turn = 0.0 if self._ahead_straight(ref) else self._ahead_turn(ref)
            if turn != 0.0 and self._in_wide_pass():
                sides = [sd for sd in sides if sd[1] * turn > 0]
            abort = (self.avoid_mode == 'pass' and not static and block['s'] > 0.2
                     and not self._ahead_straight(ref)
                     and (not self._in_wide_pass() or self.avoid_side * turn < 0))
            if self.avoid_mode == 'pass' and not static and self._ref_in_no_pass(ref, self.no_pass_abort):
                abort = True                       # この先が回り込まない区域 (⑤・坂道) → 後ろにつく
            if abort:
                sides = []
            want = 'pass' if (sides and (not narrow or static)) else 'follow'
            # 回り込み ⇄ 後ろにつく は、違う判断が続いたときだけ切り替える
            if (narrow and not static) or abort:
                self._want_n = 0                   # ⑤狭い道・角の手前ではすぐ後ろにつく (待たない)
            elif self.avoid_mode in ('pass', 'follow') and want != self.avoid_mode:
                self._want_n += 1
                if self._want_n < self.avoid_switch:
                    want = self.avoid_mode
            else:
                self._want_n = 0
            if want == 'pass' and not sides:
                # 回り込みを続けるが空きが見えない周期: 直前の側と寄せ先を保つ
                sides = [(0.0, self.avoid_side)]
            if want == 'pass':
                gap, side = max(sides)
                if self.avoid_mode == 'pass' and self.avoid_side in [sd for _, sd in sides]:
                    side = self.avoid_side          # 途中で左右を入れ替えない
                # 障害物の端と壁の間の空きの真ん中を通る (端に寄せると、空きが
                # ぎりぎりのとき壁側の余裕が 0.06 m しか残らなかった)
                edge = block['lat_hi'] if side > 0 else block['lat_lo']
                gap = block['gap_left'] if side > 0 else block['gap_right']
                if gap >= 0.7 * self.avoid_pass_gap:
                    off = edge + side * 0.5 * min(gap, 0.9)
                    lim = min(self.avoid_corridor, self.avoid_pass_off_max)
                    if self._in_wide_pass():
                        lim = max(lim, self.wide_pass_off)          # でこぼこ道の上を通って抜ける
                    off = max(-lim, min(lim, off))
                    if self.avoid_mode == 'pass' and side == self.avoid_side:
                        # 回り込みの途中は寄せ先を保ち、空きが狭く見えたときだけ 1 周期 0.02 m まで中央へ戻す
                        # (✎ 2026-09-29、ユーザー指摘)。L1 の南は駐車枠の前 (x 1.86〜5.58) だけ壁が無く、枠の短い
                        # 仕切りが見えたり見えなかったりして空きの読みが周期ごとに 0.5〜0.9 m で揺れ、寄せ先も揺れて蛇行した
                        prev = self.avoid_offset
                        off = prev if abs(off) >= abs(prev) else prev + max(-0.02, min(0.02, off - prev))
                else:
                    off = self.avoid_offset         # 空きが見えない周期は直前の寄せ先
                mode = 'pass'
                self.avoid_side, self.avoid_offset = side, off
                self._pass_static_until = now + 1.0 if static else getattr(self, '_pass_static_until', 0.0)
                if static and self._in_boxes(self.static_swap_boxes, None) and now - self._static_swap_done > 5.0:
                    # 西へ走るので左 = 南の車線 (+1 = 左の分岐) / 右 = 北 (−1 = 本線)
                    self._static_swap_done = now
                    self.pub_lane_swap.publish(Int8(data=1 if side > 0 else -1))
                    self.get_logger().info(f"止まった車を{'左' if side > 0 else '右'}から避ける → 参照線をその側の車線へ")
                self.avoid_until = now + self.avoid_hold
            else:
                mode = 'follow'
                margin, decel = self.avoid_follow_margin, self.avoid_follow_decel
                if narrow:
                    # ⑤では早めに緩く減速する: 2.9 m/s のまま 1 m まで詰めてから急制動すると、
                    # 向きが仕切り側へ振れて擦った (9/27 夜 ゴースト A v2・v3、3 回とも同じ形)
                    margin, decel = margin + 0.2, 0.5 * decel
                # 車間に速度比例の分 (車間時間) を足す: 前の車が急に止まる (ゴールで停止する
                # ゴースト) と v_obs の推定が遅れ、固定の車間 0.55 m では 1.8 m/s で追突した
                # (9/27 夜 ゴースト A v2・v8)
                margin += self.avoid_follow_headway * max(self.speed_est, 0.0)
                if (self._in_boxes(self.static_swap_boxes, None)
                        and self.obs_speed < self.static_v):
                    # ⑤の手前で止まっている (らしい) 車には、回り込みを始められる距離で止まる (✎ 2026-10-03)。0.45 m まで
                    # 詰めると「0.7 m より近く進路に重なる → 回り込みを始めない」に掛かって永久に始められず、4 s 待って
                    # 入り直し → 下がる間に見失って止まった車の判断 (2 s) がやり直し → また詰める、をくり返していた (sn)
                    margin = max(margin, self.avoid_pass_min_s + 0.15)
                d = max(0.0, block['s'] - margin)
                # 車間が詰まるほど、前の車の推定速度を使う割合を下げ、車間 0 で止まる (✎ 2026-09-28)。
                # 止まっている車の推定速度が差分のちらつきで 0.2〜0.7 m/s になり、車間がなくなっても
                # その速さで押し続けてぶつかっていた (⑤で止まった車の後ろ、18 回接触)
                v_follow = self.obs_speed * min(1.0, d / 0.3) + math.sqrt(2.0 * decel * d)
                if self._in_boxes(self.narrow_follow_boxes, None) and self.obs_speed >= self.static_v:
                    # ⑤とその手前では、走っている前の車と等速 (車間の余りの分だけ速く、追いつかない)。止まった車は通常の減速
                    # (止まった車にも掛けると近づくのが遅くなり、⑤をふさがれた場面が 1 周 2 s 遅くなった)
                    v_follow = min(v_follow, max(0.0, self.obs_speed) + self.narrow_follow_gain * d)
        elif self.avoid_mode == 'pass' and now < self.avoid_until:
            mode, off = 'pass', self.avoid_offset     # 一瞬見えなくなっても続ける
        if mode != self.avoid_mode:
            if self.avoid_mode == 'pass' and mode != 'pass':
                self._pass_exit = (now, self.avoid_offset)
            elif mode == 'pass':
                self._pass_exit = None
            if mode:
                self.avoid_n[mode] += 1
                b = block or {}
                self.get_logger().info(
                    f"障害物 → {'回り込み (' + ('左' if self.avoid_side > 0 else '右') + ')' if mode == 'pass' else '後ろにつく'}"
                    f" [{self.avoid_n[mode]} 回目] s={b.get('s', float('nan')):.2f} lat={b.get('lat', float('nan')):+.2f}"
                    f" 空き L/R={b.get('gap_left', float('nan')):.2f}/{b.get('gap_right', float('nan')):.2f}"
                    f" v_obs={self.obs_speed:.2f}")
            else:
                self.get_logger().info("障害物なし → 参照線へ戻る")
            self.avoid_mode = mode
        if self._avoid_dump is not None:
            px, py, pyaw = self._dump_pose or (0.0, 0.0, 0.0)
            # 抜かない理由の切り分け用: 目標速度・相手の推定速度・前方が直線か
            self._avoid_dump.write(f"{now:.3f},{len(obs)},{mode},{px:.2f},{py:.2f},"
                                   f"{self._v_ref_now:.2f},{self.obs_speed:.2f},{int(self._ahead_straight(ref))},"
                                   + ";".join(f"{o['s']:.2f}/{o['lat']:+.2f}" for o in obs) + "\n")
        follow = [1.0 if mode == 'follow' else 0.0, float(self.obs_speed),
                  float((block or {}).get('s', -1.0)) if mode == 'follow' else -1.0]
        if (follow[0] != (self._follow_last or [None])[0]) or now - self._follow_pub_t >= 0.1:
            self._follow_pub_t = now
            self._follow_last = follow
            self.pub_follow.publish(Float32MultiArray(data=follow))
        if mode != 'pass':
            caps = []
        elif now < getattr(self, '_pass_static_until', 0.0):
            v_follow = self.static_pass_speed      # 止まった車の横を抜ける間 (狭い所なので速さを抑える)
        return caps, v_follow, off

    def _pass_worth(self, ref, block=None):
        """回り込みを始めてよい場面か: 前方がほぼまっすぐで、相手が十分遅く、禁止区域の外。

        相手の速度は平滑の遅い方で見る: 速く追う obs_speed は周期ごとに 0.1〜1.7 と
        ばらつき、同じ速さの相手を「遅い」と誤判定して⑤の直前で回り込んだ (v10 A 2 本目)。
        """
        # 始めるのは前方がまっすぐなときだけ (⑦でこぼこ道の区間でも)。角の途中で内側から始めると、L1 に入ったところで
        # 空きがなくなってやめ、横に 0.3〜0.4 m 振れた (✎ 2026-09-29)。縦の直線で始めた回り込みは角の内側を通って続けてよい
        if not (self._ahead_straight(ref)
                and self.obs_speed_slow < self.avoid_pass_speed_frac * self._v_ref_now):
            return False
        # 距離が縮まっているか、後ろについて自車が目標より明らかに遅く抑えられているときだけ。後ろについている間は
        # 前の車に速さを合わせるので車間は縮まらない (縮まることだけを条件にすると遅い車を抜けなくなった)
        held_back = (self.avoid_mode == 'follow'
                     and self.speed_est < self.avoid_pass_speed_frac * self._v_ref_now)
        if self._closing_rate() < self.pass_min_closing and not held_back:
            return False                        # 同じ速さの車を「遅い」と見誤った
        if self.no_pass_boxes:
            if self._dump_pose is None:
                return False
            if self._ref_in_no_pass(ref, self.no_pass_ahead):
                return False                    # 回り込み終える前に、回り込まない区域に入る
            px, py, pyaw = self._dump_pose
            pts = [(px, py)]
            if block is not None:
                c, s_ = math.cos(pyaw), math.sin(pyaw)
                pts.append((px + c * block['x'] - s_ * block['y'],
                            py + s_ * block['x'] + c * block['y']))
            for x0, y0, x1, y1 in self.no_pass_boxes:
                if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in pts):
                    return False
        return True

    def _closing_rate(self):
        """同じ前の車との車間が直近 closing_window 秒で縮まった速さ [m/s]。履歴が足りなければ 0。"""
        if not self._s_hist:
            return 0.0
        t1, s1 = self._s_hist[-1]
        old = [(t, s) for t, s in self._s_hist if t1 - t >= self.closing_window]
        if not old:
            return 0.0
        t0, s0 = old[-1]
        return (s0 - s1) / (t1 - t0)

    def _in_boxes(self, boxes, block):
        """自車 (と障害物) がどれかの箱に入っているか。"""
        if not boxes or self._dump_pose is None:
            return False
        px, py, pyaw = self._dump_pose
        pts = [(px, py)]
        if block is not None:
            c, s_ = math.cos(pyaw), math.sin(pyaw)
            pts.append((px + c * block['x'] - s_ * block['y'], py + s_ * block['x'] + c * block['y']))
        return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in boxes for x, y in pts)

    def _in_wide_pass(self):
        """自車が、広く回り込んでよい区域 (⑦でこぼこ道の縦の区間〜下の左の角) にいるか。"""
        if self._dump_pose is None:
            return False
        x, y = self._dump_pose[0], self._dump_pose[1]
        return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in self.wide_pass_boxes)

    def _ref_in_no_pass(self, ref, dist_m):
        """自車の位置か、参照線の先 dist_m までの点が、回り込まない区域に入るか。"""
        if not self.no_pass_boxes or self._dump_pose is None or ref is None:
            return False
        px, py, pyaw = self._dump_pose
        c, s_ = math.cos(pyaw), math.sin(pyaw)
        pts = [(px, py)]
        arc, prev = 0.0, None
        for rx, ry in ref:
            if prev is not None:
                arc += math.hypot(rx - prev[0], ry - prev[1])
                if arc > dist_m:
                    break
            prev = (rx, ry)
            pts.append((px + c * rx - s_ * ry, py + s_ * rx + c * ry))
        return any(x0 <= x <= x1 and y0 <= y <= y1
                   for x0, y0, x1, y1 in self.no_pass_boxes for x, y in pts)

    def _ahead_turn(self, ref):
        """参照線が前方 avoid_pass_straight_m で曲がる向き (+1 左 / −1 右)。"""
        p = np.asarray(ref)
        seg = np.diff(p, axis=0)
        arc = np.cumsum(np.hypot(seg[:, 0], seg[:, 1]))
        j = max(1, int(np.searchsorted(arc, self.avoid_pass_straight)))
        ang = np.unwrap(np.arctan2(seg[:j + 1, 1], seg[:j + 1, 0]))
        return 1.0 if ang[-1] >= ang[0] else -1.0

    def _ahead_straight(self, ref):
        """参照線が前方 avoid_pass_straight_m でほぼまっすぐか。"""
        p = np.asarray(ref)
        seg = np.diff(p, axis=0)
        L = np.hypot(seg[:, 0], seg[:, 1])
        arc = np.cumsum(L)
        j = max(1, int(np.searchsorted(arc, self.avoid_pass_straight)))
        ang = np.unwrap(np.arctan2(seg[:j + 1, 1], seg[:j + 1, 0]))
        return float(np.max(ang) - np.min(ang)) <= self.avoid_pass_turn

    def _finish_cap(self, now):
        """ゴール後モードの速度上限 [m/s]。モード外なら None。

        入った瞬間に寄せる側と速度を固定する (途中で左右が入れ替わると蛇行する)。
        """
        if (now - self.t_finish) >= self.offset_timeout:
            self.finish = None
            return None
        if self.finish is None:
            side = self.finish_req if self.finish_req != 0 else self._finish_side()
            # 出発点は推定速度と直前の指令の大きい方。推定だけだと、ゴールの瞬間に
            # 推定が実速度より低く出た (9/27: 推定 0.15、実速度 2.9) とき上限が
            # 一気に 0 になり、約 5 m/s² の急ブレーキになった
            v0 = max(self.speed_est, self.v_cmd_prev, 0.0)
            self.finish = dict(side=side, v0=v0, t0=now)
            self.get_logger().info(
                f"ゴール後: {'左' if side > 0 else '右'}の端へ寄せて減速 "
                f"(v0={v0:.2f} m/s [推定 {self.speed_est:.2f} / 指令 {self.v_cmd_prev:.2f}], "
                f"{self.finish_decel:.1f} m/s²)")
        f = self.finish
        return max(0.0, f['v0'] - self.finish_decel * (now - f['t0']))

    def _finish_side(self):
        """寄せる側を自動で決める (+1 左 / -1 右)。

        前方 2 m で曲がっているなら、そのカーブの外側 (後続車はイン側を抜ける)。
        ほぼ直線なら、車体座標の局所地図で寄せた先に余地が大きい側。
        """
        p = np.asarray(self.ref)
        seg = np.diff(p, axis=0)
        L = np.hypot(seg[:, 0], seg[:, 1])
        arc = np.cumsum(L)
        j = max(1, int(np.searchsorted(arc, 2.0)))
        ang = np.unwrap(np.arctan2(seg[:j + 1, 1], seg[:j + 1, 0]))
        turn = float(ang[-1] - ang[0])
        if abs(turn) >= self.finish_turn:
            return -1 if turn > 0 else 1
        # 0.8 m 先の参照点から左右に寄せた点の空き
        i = min(len(p) - 2, int(np.searchsorted(arc, 0.8)))
        tx, ty = seg[i] / max(1e-6, L[i])
        room = {}
        for side in (1, -1):
            x = p[i + 1, 0] - side * ty * self.finish_off
            y = p[i + 1, 1] + side * tx * self.finish_off
            room[side] = float(mppi_core.sdf_lookup(self.sdf, x, y))
        return 1 if room[1] >= room[-1] else -1

    def _cb_scan_onc(self, msg):
        """前方の最も近いものが、自車の速さより明らかに速く近づいてくるか (向かってくる車)。"""
        n = len(msg.ranges)
        if n == 0:
            return
        i0 = int((-self.onc_cone - msg.angle_min) / msg.angle_increment)
        i1 = int((self.onc_cone - msg.angle_min) / msg.angle_increment)
        r = np.asarray(msg.ranges[max(0, i0):min(n, i1 + 1)], dtype=float)
        r = r[np.isfinite(r) & (r > msg.range_min) & (r < self.onc_range)]
        now = self._now()
        if r.size == 0:
            self._onc_hist.clear()
            self._onc_n = 0
            return
        k = int(np.argmin(r))
        d = float(r[k])
        if abs(self._yaw_rate) > self.onc_max_yr:
            self._onc_hist.clear()                # 曲がっている間は数えない (前方の壁が入れ替わる)
            self._onc_n = 0
            return
        self._onc_hist.append((now, d))
        while self._onc_hist and now - self._onc_hist[0][0] > self.onc_window:
            self._onc_hist.popleft()
        if len(self._onc_hist) >= 6 and now - self._onc_hist[0][0] > 0.6 * self.onc_window:
            tt = np.array([t_ for t_, _ in self._onc_hist]) - now
            dd = np.array([d_ for _, d_ in self._onc_hist])
            a, b = np.polyfit(tt, dd, 1)          # d = a t + b
            rate = -a
            smooth = float(np.max(np.abs(dd - (a * tt + b)))) < self.onc_fit_tol
            own = max(0.0, self.speed_est)
            if smooth and own + self.onc_rel < rate < own + self.onc_rel_max:
                self._onc_n += 1
            else:
                self._onc_n = 0
            if self._onc_n >= self.onc_confirm:
                if now >= self._onc_until:
                    rr = np.asarray(msg.ranges[max(0, i0):min(n, i1 + 1)], float)
                    ang = msg.angle_min + (max(0, i0) + int(np.argmin(np.where(np.isfinite(rr), rr, 1e9)))) * msg.angle_increment
                    self._onc_side = -1.0 if ang > 0.0 else 1.0     # 向かってくる車の反対側へ (真正面なら左)
                    self.get_logger().warn(f"向かってくる車 (前 {d:.2f} m、{rate:.1f} m/s で近づく) → {self.onc_speed:.1f} m/s・"
                                           f"{'左' if self._onc_side > 0 else '右'}へ寄せる")
                self._onc_until = now + self.onc_hold

    def _cb_oncoming(self, msg):
        """/fusion/oncoming [距離, 近づく速さ, 車から見た向き]。減速と寄せ方は _cb_scan_onc と同じ。"""
        if len(msg.data) < 3:
            return
        now = self._now()
        if now >= self._onc_until:
            self._onc_side = -1.0 if msg.data[2] > 0.0 else 1.0
            self.get_logger().warn(f"向かってくる車 (前 {msg.data[0]:.2f} m、地図の上で {msg.data[1]:.1f} m/s) → {self.onc_speed:.1f} m/s・"
                                   f"{'左' if self._onc_side > 0 else '右'}へ寄せる")
        self._onc_until = now + self.onc_hold

    def _intent(self, now):
        """判断層の意図 → 横オフセット 1 本 + コリドー帯の拡張。"""
        off = 0.0
        if now < self._onc_until:
            off += self._onc_side * self.onc_offset       # 向かってくる車の反対側へ
        if self.gate_dir != 0:
            off += self.gate_dir * self.gate_off
        # 判断層 overtake_gate の横オフセットは、MPPI 自身が回り込むとき (avoid_enable) は使わない (✎ 2026-09-29)。
        # 実機では決勝で opponent_detector の空き (LiDAR) から出たオフセットが MPPI の寄せに重なり、空きの読みは
        # 駐車枠の仕切り板が見えたり見えなかったりして揺れる (ユーザー指摘)。sim では opponent_detector を起動しないので出ていなかった
        if not self.avoid_enable and (now - self.t_overtake) < self.offset_timeout:
            off += self.overtake_offset
        corridor = None
        if abs(off) > 1e-6:
            # 追い越しはコリドーの外に出る動作 (M6)。帯 b を広げて表し、
            # 壁項 (物理下限 0.123 m) はそのまま効かせる。
            corridor = mppi_core.DEFAULT_PARAMS['corridor_half_m'] + abs(off)
        return off, corridor

    def _rivals(self, now):
        opp = self.opponent
        if opp is None or (now - self.t_opp) > self.offset_timeout:
            return None
        if not opp.stable_detected or opp.distance_m > 2.5:
            return None
        x = opp.distance_m * math.cos(opp.bearing_rad)
        y = opp.distance_m * math.sin(opp.bearing_rad)
        v_opp = max(0.0, self.speed_est - opp.closing_speed_mps)
        return [dict(x=x, y=y, yaw=0.0, vx=v_opp, vy=0.0,
                     half_len=0.125, radius=0.110)]

    # -----------------------------------------------------------------
    def _healthy(self):
        now = self._now()
        if now < self.unhealthy_until:
            return False
        if not self._inputs_ok(now):
            return False
        if len(self.solve_ms) >= 30:
            p95 = float(np.percentile(np.asarray(self.solve_ms), 95))
            if p95 > self.p95_limit:
                self.unhealthy_until = now + self.unhealthy_hold
                # 計測窓を空にする。残したままだと、縮退中は compute() が
                # 呼ばれず窓が更新されないので、超過した p95 が永久に残って
                # 二度と復帰しない (実測でラッチした)。
                self.solve_ms.clear()
                self.get_logger().warn(f"solve p95 {p95:.1f}ms → fallback")
                return False
        return True

    def _tick_health(self):
        m = Bool()
        m.data = bool(self._healthy())
        self.pub_health.publish(m)

    def _publish_diag(self, res, ms):
        d = res.diag
        m = Float32MultiArray()
        # [n_eff, solve_ms, room_min, wall_depth, wall_active, obs_active,
        #  bound_active, dt_capped, lambda_eff, j_min,
        #  v_tgt[0], min(v_tgt), v_free, 速度係数 f, v_lead (無効は -1), 解の速度]
        m.data = [float(res.n_eff), float(ms),
                  float(d['room_min'] if math.isfinite(d['room_min'])
                        else -1.0),
                  float(d['wall_depth_m']), float(d['wall_active']),
                  float(d['obs_active']), float(d['bound_active']),
                  float(d['dt_capped']), float(d['lambda_eff']),
                  float(d['j_min'])]
        vd = getattr(self, '_vdiag', (-1.0, -1.0, -1.0, -1.0))
        m.data = list(m.data) + [vd[0], vd[1], vd[2], vd[3],
                                 float(self._v_lead) if self._v_lead is not None else -1.0,
                                 float(res.speed_mps)]
        self.pub_diag.publish(m)

    def _publish_pred(self, res):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'base_link'
        for x, y in res.traj_xy:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_pred.publish(path)


main = spin_controller(MppiController)

if __name__ == '__main__':
    main()
