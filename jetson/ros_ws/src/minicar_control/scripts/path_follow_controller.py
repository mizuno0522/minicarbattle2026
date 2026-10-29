#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
経路追従コントローラ (Pure Pursuit)。

local_planner が出した /plan (base_link のローカル経路) を追う。
lane_follow がコリドー中心線への横偏差を Stanley で潰すのに対し、
こちらは「計画された経路」を追うので、他車回避や矢印ゲートの寄せなど
経路側で表現された意図をそのまま走れる。

速度は plan の推奨値 (曲率と余裕から算出) に、路面/区間の係数を掛けて決める。
経路が古い・無効なときは指令を出さない (BT が別の枝へ落ちる)。
"""

import math
import os
import sys

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from std_msgs.msg import Float32

from minicar_msgs.msg import (SurfaceState, ZoneState, PlanStatus)
from nav_msgs.msg import Path

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_LANE_FOLLOW, steer_map_from_params, steer_to_norm)

def pure_pursuit_steer(xs, ys, lookahead, wheelbase, max_steer):
    """
    経路上で車から lookahead だけ離れた点を狙う操舵角。

    δ = atan(2 L sin(α) / ld)   (α は目標点の方位)
    minicar_planning/path_search.py と同じ式。パッケージをまたぐ import を
    避けるためここにも置いてある (test_planner.py が両者の一致を確認する)。
    """
    tx, ty = None, None
    for x, y in zip(xs, ys):
        if math.hypot(x, y) >= lookahead:
            tx, ty = x, y
            break
    if tx is None:
        if not xs:
            return 0.0, None
        tx, ty = xs[-1], ys[-1]
    ld = max(0.05, math.hypot(tx, ty))
    alpha = math.atan2(ty, tx)
    steer = math.atan2(2.0 * wheelbase * math.sin(alpha), ld)
    return max(-max_steer, min(max_steer, steer)), (tx, ty)


class PathFollowController(ControllerBase):

    def __init__(self):
        super().__init__('path_follow_controller', 'path_follow',
                         PRIORITY_LANE_FOLLOW, rate_hz=30.0)

        d = self.declare_parameter
        d('wheelbase_m', 0.210)
        d('lookahead_m', 0.45)
        d('lookahead_speed_gain', 0.18)   # 速いほど遠くを見る
        d('max_steer_rad', 0.42)
        d('steer_scale', 2.4)
        d('steer_map_cmd', [0.0])      # 舵の指令 ↔ 曲率の表 (mppi_controller の説明と同じ)。[0.0] で steer_scale の比例
        d('steer_map_kappa', [0.0])
        d('plan_timeout_s', 0.4)
        d('v_min', 0.5)
        d('f_low_mu', 0.65)
        d('f_high_mu', 0.9)
        d('f_rough', 0.7)
        d('f_narrow', 0.75)
        d('f_light', 0.85)
        d('f_slope', 0.9)
        d('start_ramp_s', 1.0)
        d('v_start', 0.7)

        p = self.get_parameter
        self.L = float(p('wheelbase_m').value)
        self.ld0 = float(p('lookahead_m').value)
        self.ld_gain = float(p('lookahead_speed_gain').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.steer_scale = float(p('steer_scale').value)
        self.steer_map = steer_map_from_params(p('steer_map_cmd').value, p('steer_map_kappa').value)
        if self.steer_map is not None:
            # 上限は広い方の端 (左右で違うとき、狭い方は steer_to_norm が指令 ±1 で止める)
            k_end = max(self.steer_map[1][-1], -self.steer_map[1][0])
            self.max_steer = min(self.max_steer, math.atan(k_end * self.L))
        self.plan_timeout = float(p('plan_timeout_s').value)
        self.v_min = float(p('v_min').value)
        self.f_low_mu = float(p('f_low_mu').value)
        self.f_high_mu = float(p('f_high_mu').value)
        self.f_rough = float(p('f_rough').value)
        self.f_narrow = float(p('f_narrow').value)
        self.f_light = float(p('f_light').value)
        self.f_slope = float(p('f_slope').value)
        self.start_ramp = float(p('start_ramp_s').value)
        self.v_start = float(p('v_start').value)

        self.path = None
        self.path_stamp = None
        self.status = None
        self.surface = None
        self.zone = None
        self.speed = 0.0
        self.activate_time = None
        self._last_steer = 0.0

        self.create_subscription(Path, '/plan', self.cb_path, 1)
        self.create_subscription(PlanStatus, '/plan/status', self.cb_status, 10)
        self.create_subscription(SurfaceState, '/surface_state',
                                 self.cb_surface, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.pub_steer_dbg = self.create_publisher(Float32, '/control/steer_rad', 10)

    # -----------------------------------------------------------------
    def cb_path(self, msg: Path):
        # 鮮度はメッセージのタイムスタンプで見る。到着が遅れた古い経路を
        # 追うと、すでに通り過ぎた場所へ舵を切ることになる。
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if t > 0.0 and (now - t) > self.plan_timeout:
            return
        self.path = msg
        self.path_stamp = t if t > 0.0 else now

    def cb_status(self, msg: PlanStatus):
        self.status = msg

    def cb_surface(self, msg: SurfaceState):
        self.surface = msg

    def cb_zone(self, msg: ZoneState):
        self.zone = msg

    def on_activate(self):
        self.activate_time = self.get_clock().now()

    # =================================================================
    def compute(self):
        if self.path is None or self.path_stamp is None or not self.path.poses:
            return None
        age = (self.get_clock().now().nanoseconds * 1e-9) - self.path_stamp
        if age > self.plan_timeout:
            # 経路が途切れた: 直前の舵で低速前進 (止まると救済扱いになる)
            return make_cmd(speed_mps=self.v_min * 0.6,
                            steer_norm=self._to_norm(self._last_steer))

        xs = [ps.pose.position.x for ps in self.path.poses]
        ys = [ps.pose.position.y for ps in self.path.poses]

        v_plan = (self.status.target_speed_mps
                  if self.status is not None and self.status.valid else self.v_min)
        if self.status is not None and self.status.valid and v_plan <= 0.05:
            # プランナが「止まれる余裕が無い」と判断した。無理に前進しない。
            # (この状態が続けば BT がスタック検出 → 脱出へ進む)
            return make_cmd(speed_mps=0.0, brake=True)
        ld = self.ld0 + self.ld_gain * max(0.0, v_plan)
        steer, _ = pure_pursuit_steer(xs, ys, ld, self.L, self.max_steer)

        v = v_plan * self._speed_factor()
        if self.activate_time is not None:
            t = (self.get_clock().now() - self.activate_time).nanoseconds * 1e-9
            if t < self.start_ramp:
                v = min(v, self.v_start + (v - self.v_start) * (t / self.start_ramp))
        v = max(self.v_min, v)

        self._last_steer = steer
        self._pub_debug(steer)
        return make_cmd(speed_mps=v, steer_norm=self._to_norm(steer))

    # -----------------------------------------------------------------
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

    def _to_norm(self, steer_rad):
        return steer_to_norm(steer_rad, self.steer_scale, self.steer_map, self.L)

    def _pub_debug(self, steer_rad):
        m = Float32()
        m.data = float(steer_rad)
        self.pub_steer_dbg.publish(m)


main = spin_controller(PathFollowController)

if __name__ == '__main__':
    main()
