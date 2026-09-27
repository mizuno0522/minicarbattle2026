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
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int8
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped

from minicar_msgs.msg import (FusionState, OpponentInfo, PlanStatus,
                              SurfaceState, ZoneState)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_LANE_FOLLOW)
import mppi_core


class MppiController(ControllerBase):
    TUNABLE_CORE = ('w_cte', 'w_head', 'w_v', 'w_v_under_frac', 'w_wall',
                    'w_obs', 'w_bound', 'w_dsteer', 'w_steer', 'w_term',
                    'smooth_window', 'lp_cutoff_hz', 'lambda_temp',
                    'w_wall_hard', 'wall_hard_m',
                    'arc_step2_m', 'n_steps1', 'cost_decay',   # 二段の刻み・距離減衰 (G0 ③)
                    'rollout_a_accel', 'rollout_a_decel',  # 予測内の加減速上限 (高速前提ではプラントに合わせる)
                    'disc_radius_m', 'wall_floor_m')       # 車体の幾何 (シャシを替えるとき。既定は M-05)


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
        d('steer_realization', 1.0)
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
            v_max_mps=float(g('v_max')),
        )
        for k in self.TUNABLE_CORE:
            v = g(k)
            self.core_params[k] = int(v) if isinstance(
                mppi_core.DEFAULT_PARAMS[k], int) else float(v)
        self.core_params['disc_centers_m'] = tuple(float(v) for v in g('disc_centers_m'))
        self.steer_ema = float(g('steer_ema_alpha'))
        self.steer_prev = None
        self.N = int(g('n_steps'))
        self.arc_step = float(g('arc_step_m'))
        self.steer_scale = float(g('steer_scale'))
        self.max_steer = float(g('max_steer_rad'))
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
        self.cycle = 0
        self.solve_ms = deque(maxlen=90)
        self.neff_bad = 0
        self.unhealthy_until = 0.0
        self.activate_time = None

        self.create_subscription(OccupancyGrid, '/fusion/local_map',
                                 self.cb_map, 1)
        self.create_subscription(Path, '/route/reference', self.cb_ref, 1)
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
        self.t_map = t

    def cb_ref(self, msg: Path):
        t = self._fresh(msg.header, self.ref_timeout)
        if t is None or len(msg.poses) < 2:
            return
        pts = np.asarray([(p.pose.position.x, p.pose.position.y)
                          for p in msg.poses])
        # プレビューの折れ点 (八角コーナーの曲率スパイク |k| > k_vehicle) を
        # 車が実際に描ける線に丸める。単体ハーネスで cte p95 0.39 → 0.16。
        half = 2
        sm = np.empty_like(pts)
        for i in range(len(pts)):
            lo, hi = max(0, i - half), min(len(pts), i + half + 1)
            sm[i] = pts[lo:hi].mean(axis=0)
        self.ref = sm
        self.t_ref = t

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

    # =================================================================
    def compute(self):
        now = self._now()
        if not self._inputs_ok(now):
            return None

        ref = [tuple(p) for p in self.ref]
        v_tgt = self._speed_targets(ref)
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

        t0 = time.perf_counter()
        res = mppi_core.solve((self.steer_est, self.speed_est), ref,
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
        tgt = self.core_params['steer_realization'] * res.steer_rad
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
        if self._v_lead is not None:
            v = min(v, self._v_lead)
        if self.activate_time is not None:
            t = (self.get_clock().now()
                 - self.activate_time).nanoseconds * 1e-9
            if t < self.start_ramp:
                v = min(v, self.v_start
                        + max(0.0, v - self.v_start) * (t / self.start_ramp))
        if v_fin is not None:
            v = min(v, v_fin)          # ゴール後は 0 まで下げてよい (v_min の下限を外す)
        else:
            v = max(self.v_min, v)
        self.v_cmd_prev = v
        steer = float(res.steer_rad)
        if self.steer_ema > 0.0:
            if self.steer_prev is None:
                self.steer_prev = steer
            steer = self.steer_ema * self.steer_prev + (1.0 - self.steer_ema) * steer
            self.steer_prev = steer
        steer_norm = max(-1.0, min(1.0, steer * self.steer_scale))
        return make_cmd(speed_mps=v, steer_norm=steer_norm)

    # -----------------------------------------------------------------
    def _inputs_ok(self, now):
        if self.sdf is None or (now - self.t_map) > self.map_timeout:
            return False
        if self.ref is None or (now - self.t_ref) > self.ref_timeout:
            return False
        if self.route_status is None or not self.route_status.valid:
            return False
        return True

    def _speed_targets(self, ref):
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
            d = max(0.0, self.fusion.free_ahead_m - self.stop_margin)
            v_free = math.sqrt(2.0 * self.decel * d) if d > 0.02 else 0.0

        if (self.use_route_cap and self.route_status is not None
                and self.route_status.target_speed_mps > 0.0):
            v_free = min(v_free, float(self.route_status.target_speed_mps))
        f = self._speed_factor()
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

    def _intent(self, now):
        """判断層の意図 → 横オフセット 1 本 + コリドー帯の拡張。"""
        off = 0.0
        if self.gate_dir != 0:
            off += self.gate_dir * self.gate_off
        if (now - self.t_overtake) < self.offset_timeout:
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
