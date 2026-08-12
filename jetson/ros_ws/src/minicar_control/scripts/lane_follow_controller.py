#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
コリドー追従コントローラ (通常走行の主軸)。

lane_detector が出す中心線に対する Stanley 制御:
    delta = heading_error + atan(k * cross_track_error / (v + eps))

Pure Pursuit ではなく Stanley を選んだ理由:
  - 低速域 (0.5-2 m/s) で横偏差の収束が速い
  - 狭い道(⑤ 車幅22cm に対し通路が狭い)で横位置の精度が要る
  - 前輪操舵の自転車モデルと相性がよい

さらにコースのギミックに応じて速度と操舵ゲインを変える:
  - 曲率が大きいほど減速 (横加速度上限から逆算)
  - 低μ路(④)ではさらに減速し、操舵レートも抑える
  - でこぼこ道(⑦)では画像がぶれるので減速し、操舵を鈍らせる
  - 狭い道(⑤)では中心維持を優先して減速
  - 矢印ゲート(⑥)では BT から指示された側にオフセットを与えて進路を選ぶ
"""

import math

from std_msgs.msg import Float32, Int8

from minicar_msgs.msg import LaneInfo, SurfaceState, ZoneState
from nav_msgs.msg import Odometry

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_LANE_FOLLOW)


class LaneFollowController(ControllerBase):

    def __init__(self):
        super().__init__('lane_follow_controller', 'lane_follow',
                         PRIORITY_LANE_FOLLOW, rate_hz=30.0)

        # --- Stanley ---
        self.declare_parameter('stanley_k', 1.6)
        self.declare_parameter('stanley_eps', 0.5)
        self.declare_parameter('heading_gain', 0.9)
        self.declare_parameter('max_steer_rad', 0.42)     # 実舵角の上限
        self.declare_parameter('steer_norm_per_rad', 2.38)  # 1.0 / max_steer

        # --- 速度プロファイル ---
        self.declare_parameter('v_max', 2.2)
        self.declare_parameter('v_min', 0.5)
        self.declare_parameter('lateral_accel_limit', 4.0)   # [m/s^2]
        # 見通し距離 → 速度上限の係数。free_distance_m にこれを掛ける。
        # 大きいほど直線を攻められるが前方余裕は減る。
        self.declare_parameter('sight_speed_gain', 2.0)
        self.declare_parameter('v_start', 0.8)
        self.declare_parameter('start_ramp_s', 0.6)

        # --- 区間ごとの速度係数 ---
        self.declare_parameter('speed_factor_low_mu', 0.55)
        self.declare_parameter('speed_factor_high_mu', 0.85)
        self.declare_parameter('speed_factor_rough', 0.55)
        self.declare_parameter('speed_factor_narrow', 0.5)
        self.declare_parameter('speed_factor_light', 0.7)
        self.declare_parameter('speed_factor_slope', 0.9)

        # --- 区間ごとの操舵係数 ---
        self.declare_parameter('steer_factor_low_mu', 0.65)
        self.declare_parameter('steer_factor_rough', 0.7)

        # --- 矢印ゲートでの横オフセット ---
        self.declare_parameter('gate_offset_m', 0.16)
        self.declare_parameter('lane_timeout_s', 0.5)

        p = self.get_parameter
        self.k = float(p('stanley_k').value)
        self.eps = float(p('stanley_eps').value)
        self.h_gain = float(p('heading_gain').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.steer_scale = float(p('steer_norm_per_rad').value)
        self.v_max = float(p('v_max').value)
        self.v_min = float(p('v_min').value)
        self.ay_limit = float(p('lateral_accel_limit').value)
        self.sight_gain = float(p('sight_speed_gain').value)
        self.v_start = float(p('v_start').value)
        self.start_ramp = float(p('start_ramp_s').value)
        self.f_low_mu = float(p('speed_factor_low_mu').value)
        self.f_high_mu = float(p('speed_factor_high_mu').value)
        self.f_rough = float(p('speed_factor_rough').value)
        self.f_narrow = float(p('speed_factor_narrow').value)
        self.f_light = float(p('speed_factor_light').value)
        self.f_slope = float(p('speed_factor_slope').value)
        self.sf_low_mu = float(p('steer_factor_low_mu').value)
        self.sf_rough = float(p('steer_factor_rough').value)
        self.gate_offset = float(p('gate_offset_m').value)
        self.lane_timeout = float(p('lane_timeout_s').value)

        # --- 入力 ---
        self.lane = None
        self.lane_time = None
        self.surface = None
        self.zone = None
        self.speed = 0.0
        self.gate_dir = 0          # -1: 右 / 0: なし / +1: 左

        self.activate_time = None

        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(SurfaceState, '/surface_state', self.cb_surface, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_subscription(Int8, '/behavior/gate_direction', self.cb_gate, 10)

        self.pub_steer_dbg = self.create_publisher(Float32, '/control/steer_rad', 10)

    # -----------------------------------------------------------------
    def cb_lane(self, msg: LaneInfo):
        self.lane = msg
        self.lane_time = self.get_clock().now()

    def cb_surface(self, msg: SurfaceState):
        self.surface = msg

    def cb_zone(self, msg: ZoneState):
        self.zone = msg

    def cb_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x

    def cb_gate(self, msg: Int8):
        self.gate_dir = int(msg.data)

    def on_activate(self):
        self.activate_time = self.get_clock().now()

    # =================================================================
    def compute(self):
        # --- コリドー情報が古い / 無効 ---
        if self.lane is None or self.lane_time is None:
            return make_cmd(speed_mps=0.0, brake=True)

        age = (self.get_clock().now() - self.lane_time).nanoseconds * 1e-9
        if age > self.lane_timeout or not self.lane.valid:
            # 検出が切れたら直前の操舵を保ったまま減速する。
            # 完全停止させるとスタック扱い(3秒)になり救済を取られるため、
            # 低速で前進を続けて復帰を狙う。
            return make_cmd(speed_mps=self.v_min * 0.6,
                            steer_norm=self._last_steer_norm())

        cte = self.lane.cross_track_error_m
        he = self.lane.heading_error_rad

        # --- 矢印ゲート: 指示された側へ寄せる ---
        # cte は「コリドー中心が車から見てどちら側にあるか」(+左, lane_detector も
        # sim も y_lookahead をそのまま入れる)。左へ寄りたいときは中心がさらに
        # 左にあるように見せかければ、Stanley がその分だけ左へ寄っていく。
        # 符号を逆にすると指示と反対側の狭い道に入ってしまう。
        if self.gate_dir != 0:
            cte += self.gate_dir * self.gate_offset

        # --- Stanley ---
        v = max(abs(self.speed), 0.15)
        steer_rad = self.h_gain * he + math.atan2(self.k * cte, v + self.eps)

        # --- 区間ごとの操舵ゲイン調整 ---
        steer_rad *= self._steer_factor()
        steer_rad = max(-self.max_steer, min(self.max_steer, steer_rad))

        # --- 速度 ---
        speed = self._target_speed()

        self._pub_debug(steer_rad)
        self._last_steer = steer_rad
        return make_cmd(speed_mps=speed,
                        steer_norm=self._to_norm(steer_rad))

    # =================================================================
    def _target_speed(self):
        # 曲率から横加速度上限を満たす速度を求める
        kappa = abs(self.lane.curvature_1pm)
        if kappa > 1e-3:
            v_curve = math.sqrt(self.ay_limit / kappa)
        else:
            v_curve = self.v_max

        # 見通し距離でも制限する (壁が近いのに突っ込まない)
        v_sight = max(self.v_min, self.sight_gain * self.lane.free_distance_m)

        v = min(self.v_max, v_curve, v_sight)
        v *= self._speed_factor()

        # スタート直後のランプ (急発進によるホイールスピンを防ぐ)
        if self.activate_time is not None:
            t = (self.get_clock().now() - self.activate_time).nanoseconds * 1e-9
            if t < self.start_ramp:
                v = min(v, self.v_start + (v - self.v_start) * (t / self.start_ramp))

        return max(self.v_min, v)

    def _speed_factor(self):
        f = 1.0
        if self.surface is not None:
            if self.surface.surface == SurfaceState.SURF_LOW_MU:
                f *= self.f_low_mu
            elif self.surface.surface == SurfaceState.SURF_HIGH_MU:
                f *= self.f_high_mu
            elif self.surface.surface == SurfaceState.SURF_ROUGH:
                f *= self.f_rough
        if self.zone is not None:
            if self.zone.zone == ZoneState.ZONE_NARROW:
                f *= self.f_narrow
            elif self.zone.zone == ZoneState.ZONE_LIGHT_DISTURB:
                f *= self.f_light
            elif self.zone.zone == ZoneState.ZONE_SLOPE:
                f *= self.f_slope
        return f

    def _steer_factor(self):
        f = 1.0
        if self.surface is not None:
            if self.surface.surface == SurfaceState.SURF_LOW_MU:
                # 低μでは舵を切っても曲がらずスピンを誘発するので抑える
                f *= self.sf_low_mu
            elif self.surface.surface == SurfaceState.SURF_ROUGH:
                # 画像がぶれるので検出ノイズに過敏に反応させない
                f *= self.sf_rough
        return f

    def _to_norm(self, steer_rad):
        return max(-1.0, min(1.0, steer_rad * self.steer_scale))

    def _last_steer_norm(self):
        return self._to_norm(getattr(self, '_last_steer', 0.0))

    def _pub_debug(self, steer_rad):
        m = Float32()
        m.data = float(steer_rad)
        self.pub_steer_dbg.publish(m)


main = spin_controller(LaneFollowController)

if __name__ == '__main__':
    main()
