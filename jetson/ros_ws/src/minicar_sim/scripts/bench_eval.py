#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
1 本の走行を、レギュレーションに沿って採点する (ベンチマークの計測係)。

  python3 bench_eval.py --laps 3 --timeout 180 --out /tmp/run.json

なぜ専用に作るか:
  「55 秒で何周したか」のような自作指標では、競技の成績と直結しない。
  予選は **タイム + 手動復帰ペナルティ** で決まる。ここではその形で測る。

  救済 (手動復帰) の判定はレギュレーション定義に合わせる:
    「3 秒以上のスタック / 走行不能」→ 救済 → 予選 +5 秒/回
  自動脱出が 3 秒以内に終わればペナルティなし。つまり
  「スタック検出の回数」ではなく「3 秒を超えた回数」を数える。

出力 (JSON):
  laps / lap_times / total_time_s        走行そのもの (シム時間)
  rt_factor                              シム時間 / 実時間 (1.0 なら実時間)
  rescues / penalty_s / score_s          レギュレーション上の成績
  contacts / min_clearance_m             壁への接近 (最悪値)
  clear_p10_m / low_clear_s              壁余裕の p10 と「余裕 0.15 m 未満の秒数」
                                         (台帳 G3(c): 最悪値だけでは飽和する指標の置き換え)
  steer_jitter / yawrate_jitter          舵指令 Δ の RMS / ヨーレート Δ の RMS (平滑さ)
  ref_err_p95                            参照ラインからのズレの p95 (台帳 Q5 は 0.195 m)
  wrong_way_s                            逆走していた時間
  ref_err_mean / ref_err_max             参照ラインからのズレ
  on_mu_low / on_rough / straddle        踏みたくない路面に乗った割合
  plan_valid / data_health               計画と融合の健全性
"""

import argparse
import json
import math
import os

# 車体を覆う 3 ディスク (後軸から前方 [m]、半径 [m])。既定は M-05。シャシを替えて評価するときは
# MINICAR_BODY_DISCS="r;o1,o2,o3" (例 TT-02: "0.11;0.0,0.13,0.26") で vehicle_sim の wall_disc_* と揃える
_bd = os.environ.get('MINICAR_BODY_DISCS', '')
BODY_R = float(_bd.split(';')[0]) if _bd else 0.095
BODY_OFFSETS = tuple(float(v) for v in _bd.split(';')[1].split(',')) if _bd else (-0.05, 0.13, 0.30)
import sys
import time

import numpy as np
import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course import default_course, surface_at

from minicar_msgs.msg import PlanStatus, FusionState, DriveCommand

RESCUE_STUCK_S = 3.0        # レギュレーション: これ以上のスタックは救済扱い
QUALIFY_PENALTY_S = 5.0     # 予選: 手動復帰 1 回につき +5 秒


class BenchEval(Node):

    def __init__(self, target_laps, warmup, divider, shortcut=True, route_file='route.yaml', route_name=''):
        super().__init__('bench_eval')
        # ★ 経路で全長が違う (ショートカット 28.27m / 外周 38.07m)。
        #   ここを間違えると周回数の数え方がずれ、外周が 26% 速く見える。
        self.course = default_course(shortcut, narrow_divider=divider)
        # ★ 1 周の長さは「車が追う参照線 (route.yaml)」の実長を使う。2026-09-19 まではコース中心線
        #   (course.center) の長さで数えていて、参照線より約 8 % 短く (28.0 m 対 30.4 m)、3 周タイムが
        #   そのぶん短く出ていた。比は版をまたいで 1.076〜1.084 でほぼ一定なので過去の相対比較は有効だが、
        #   中心線を固定して参照線だけ変える A/B では「同じ距離を走る時間」の比較になってしまう
        #   (実際に半円の位置の A/B で踏んだ)。過去の値と比べる時は lap_len_src を見ること。
        self.lap_len = float(self.course.total_length)
        self.lap_len_src = 'course.center'
        try:
            import yaml
            from ament_index_python.packages import get_package_share_directory
            rp = os.path.join(get_package_share_directory('minicar_planning'), 'config', route_file)
            with open(rp) as f:
                self.lap_len = float(yaml.safe_load(f)[route_name or ('shortcut' if shortcut else 'outer')]['total_length_m'])
            self.lap_len_src = 'route.yaml'
        except Exception as e:      # noqa: BLE001
            self.get_logger().warn(f'route.yaml の全長が読めないのでコース中心線で数える: {e}')
        self.target_laps = float(target_laps)
        self.warmup = float(warmup)

        # 計時はシミュレーション時間で行う。壁時計だと CPU 負荷で
        # シムが遅れたぶんがタイムに乗り、構成の差より大きくなる。
        self.sim_now = None
        self.sim_at_t0 = None
        self.wall_t0 = None
        self._mono0 = time.monotonic()
        self.t0 = None
        self.t_start = None
        self.start_delay = 0.0
        self.finished_t = None
        self.prev = None
        self.dist = 0.0
        self.lap_marks = []          # 各周の完了時刻

        self.ref_err = []
        self.contacts = 0
        self.in_contact = False
        self.min_clear = 9.9
        self.body_min = 9.9
        self.body_clears = []
        self.body_touch_n = 0
        self.body_contacts = 0       # 車体外周が壁に達した回数 (contacts は後軸 1 点 < 0.06 m で甘い)
        self.body_min_xy = None
        self.body_contact_xy = []    # (x, y, 走行開始からの秒)
        self._body_in_contact = False
        self.stuck_since = None
        self.wall_hits = 0           # sim の剛体壁モデルが数えた接触回数 (wall_collision 時)
        self.wall_contact_n = 0
        self.wall_contact_total = 0
        self.rescues = 0
        self.stuck_episodes = 0
        self.wrong_way_s = 0.0
        self.t_prev_route = None
        self.plan_ok = 0
        self.plan_n = 0
        self.health = []
        self.speeds = []
        self.n_pose = 0
        self.on_mu_low = 0
        self.on_rough = 0
        self.straddle = 0
        self.clears = []             # 走行中の壁余裕 (odom ごと)
        self.low_clear_s = 0.0       # 余裕 0.15 m 未満で走った秒数
        self.t_prev_odom = None
        self.steers = []             # /actuator_cmd の steer_norm
        self.yawrates = []

        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_cmd, 20)
        self.create_subscription(Float32, '/sim/time', self.cb_simtime, 20)
        self.create_subscription(Odometry, '/sim/odom_truth', self.cb_odom, 20)   # 採点は真値 (車両スタックの /odom は推定値)
        self.create_subscription(PlanStatus, '/route/status', self.cb_route, 20)
        self.create_subscription(PlanStatus, '/plan/status', self.cb_plan, 20)
        self.create_subscription(FusionState, '/fusion/state', self.cb_fusion, 20)
        self.create_subscription(Bool, '/behavior/stuck', self.cb_stuck, 10)
        self.create_subscription(Float32, '/sim/wall_hits', self.cb_wall_hits, 10)
        self.create_subscription(Bool, '/sim/wall_contact', self.cb_wall_contact, 10)
        # MPPI の solve 時間 (/mppi/diag の [1])。Q1: p95 < 20 ms
        from std_msgs.msg import Float32MultiArray
        self.solve_ms = []
        self.create_subscription(Float32MultiArray, '/mppi/diag', self.cb_mppi_diag, 20)

    # -----------------------------------------------------------------
    def cb_simtime(self, m):
        self.sim_now = float(m.data)
        if self.sim_at_t0 is None:
            self.sim_at_t0 = self.sim_now
            self.wall_t0 = time.monotonic()

    def _now(self):
        """計時の基準。シムが /sim/time を出していればシム時間、
        無ければ壁時計 (古い sim との後方互換)。

        どちらも「開始からの経過秒」に揃えること。壁時計の絶対値
        (1e6 秒台) とシム時間 (0 から) を混ぜると、先に届いたほうで
        基準時刻が決まり、以後の差が負になって計測が一切進まなくなる。
        """
        if self.sim_now is not None:
            return self.sim_now
        return time.monotonic() - self._mono0

    def _clock_ready(self):
        """シム時計を少し待つ。3 秒来なければ壁時計で続行する。"""
        return (self.sim_now is not None
                or time.monotonic() - self._mono0 > 3.0)

    def cb_odom(self, m):
        if not self._clock_ready():
            return
        now = self._now()
        if self.t0 is None:
            self.t0 = now
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        if now - self.t0 < self.warmup:
            self.prev = (x, y)
            return
        # 計時は「実際に動き出した瞬間」から。固定のウォームアップ後に
        # 開始すると、アーム指令が届くまでの停止時間が成績に丸ごと乗る
        # (旧ベンチで実際に起きて、条件差より大きな見かけの差になった)。
        if self.t_start is None:
            if abs(m.twist.twist.linear.x) < 0.05:
                self.prev = (x, y)
                self.start_delay = now - self.t0 - self.warmup
                return
            self.t_start = now
        if self.prev is not None:
            self.dist += math.hypot(x - self.prev[0], y - self.prev[1])
        self.prev = (x, y)
        self.speeds.append(abs(m.twist.twist.linear.x))

        # 周回の記録
        lap = self.dist / self.lap_len
        while len(self.lap_marks) < int(lap):
            self.lap_marks.append(now - self.t_start)
        if self.finished_t is None and lap >= self.target_laps:
            self.finished_t = now

        # 壁への接近と、踏みたくない路面
        clr = self.course.clearance(x, y)
        self.min_clear = min(self.min_clear, clr)
        if self.finished_t is None:
            self.clears.append(clr)
            self.yawrates.append(m.twist.twist.angular.z)
            if self.t_prev_odom is not None and clr < 0.15:
                self.low_clear_s += max(0.0, now - self.t_prev_odom)
        self.t_prev_odom = now
        if clr < 0.06 and not self.in_contact:
            self.contacts += 1
            self.in_contact = True
        elif clr > 0.10:
            self.in_contact = False

        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        # 車体の輪郭で見た壁余裕 (上の clr は後軸の 1 点だけ)。後軸から -0.05 / +0.13 /
        # +0.30 m に半径 0.095 m の 3 ディスクを置き、外周から壁までの距離を取る。
        cx, cy = math.cos(yaw), math.sin(yaw)
        body = min(self.course.clearance(x + cx * d, y + cy * d)
                   for d in BODY_OFFSETS) - BODY_R
        if body < self.body_min:
            self.body_min_xy = (round(x, 2), round(y, 2))      # 余裕が最小になった場所 (後軸の位置)
        self.body_min = min(self.body_min, body)
        if self.finished_t is None:
            self.body_clears.append(body)
            if body < 0.0:
                self.body_touch_n += 1
        if body < 0.0 and not self._body_in_contact:
            self.body_contacts += 1
            if len(self.body_contact_xy) < 8:
                self.body_contact_xy.append((round(x, 2), round(y, 2), round(now - (self.t_start or now), 1)))
            self._body_in_contact = True
        elif body > 0.03:
            self._body_in_contact = False
        nx, ny = -math.sin(yaw), math.cos(yaw)
        sl = surface_at(x + nx * 0.11, y + ny * 0.11)
        sr = surface_at(x - nx * 0.11, y - ny * 0.11)
        self.n_pose += 1
        if 'MU_LOW' in (sl, sr):
            self.on_mu_low += 1
        if 'ROUGH' in (sl, sr):
            self.on_rough += 1
        if sl != sr and ('MU_LOW' in (sl, sr) or 'ROUGH' in (sl, sr)):
            self.straddle += 1

    def cb_mppi_diag(self, m):
        if self.t_start is not None and self.finished_t is None and len(m.data) > 1:
            self.solve_ms.append(float(m.data[1]))

    def cb_cmd(self, m):
        if self.t_start is not None and self.finished_t is None:
            self.steers.append(float(m.steer_norm))

    def cb_route(self, m):
        now = self._now()
        if m.valid:
            self.ref_err.append(abs(m.lateral_offset_m))
        if self.t_prev_route is not None and m.blocked:
            self.wrong_way_s += now - self.t_prev_route
        self.t_prev_route = now

    def cb_plan(self, m):
        self.plan_n += 1
        self.plan_ok += 1 if m.valid else 0

    def cb_fusion(self, m):
        self.health.append(m.data_health)

    def cb_wall_hits(self, m):
        self.wall_hits = int(round(m.data))

    def cb_wall_contact(self, m):
        if self.finished_t is None:
            self.wall_contact_total += 1
            if m.data:
                self.wall_contact_n += 1

    def cb_stuck(self, m):
        now = self._now()
        if m.data:
            if self.stuck_since is None:
                self.stuck_since = now
                self.stuck_episodes += 1
        else:
            if self.stuck_since is not None:
                if now - self.stuck_since >= RESCUE_STUCK_S:
                    self.rescues += 1     # 3秒を超えた = 救済 (ペナルティ)
                self.stuck_since = None

    # -----------------------------------------------------------------
    def result(self):
        now = self._now()
        if self.stuck_since is not None and now - self.stuck_since >= RESCUE_STUCK_S:
            self.rescues += 1
        t_used = ((self.finished_t or now) - (self.t_start or now))
        laps = self.dist / self.lap_len
        e = np.array(self.ref_err) if self.ref_err else np.array([float('nan')])
        v = np.array(self.speeds) if self.speeds else np.array([0.0])
        h = np.array(self.health) if self.health else np.array([float('nan')])
        completed = self.finished_t is not None
        # シム時間 / 実時間。1.0 を大きく下回るなら CPU が足りていない
        rt = 1.0
        if self.sim_at_t0 is not None and self.wall_t0 is not None:
            wall = time.monotonic() - self.wall_t0
            if wall > 1.0:
                rt = (self.sim_now - self.sim_at_t0) / wall
        penalty = QUALIFY_PENALTY_S * self.rescues
        cl = np.array(self.clears) if self.clears else np.array([float('nan')])
        st = np.array(self.steers) if len(self.steers) > 1 else np.zeros(2)
        yr = np.array(self.yawrates) if len(self.yawrates) > 1 else np.zeros(2)
        return dict(
            completed=bool(completed),
            laps=round(laps, 3),
            total_time_s=round(t_used, 2),
            start_delay_s=round(self.start_delay, 2),
            rt_factor=round(rt, 3),
            lap_time_s=round(t_used / max(0.01, laps), 2),
            lap_times=[round(t, 2) for t in self.lap_marks],
            rescues=self.rescues,
            stuck_episodes=self.stuck_episodes,
            penalty_s=round(penalty, 1),
            score_s=round(t_used + penalty, 2) if completed else None,
            contacts=self.contacts,
            min_clearance_m=round(self.min_clear, 3),
            clear_p10_m=round(float(np.nanpercentile(cl, 10)), 3),
            low_clear_s=round(self.low_clear_s, 2),
            lap_len_m=round(self.lap_len, 3), lap_len_src=self.lap_len_src,
            body_contacts=self.body_contacts,
            body_min_xy=self.body_min_xy, body_contact_xy=self.body_contact_xy,
            mppi_solve_p50_ms=round(float(np.percentile(self.solve_ms, 50)), 2) if self.solve_ms else None,
            mppi_solve_p95_ms=round(float(np.percentile(self.solve_ms, 95)), 2) if self.solve_ms else None,
            mppi_solve_max_ms=round(float(np.max(self.solve_ms)), 2) if self.solve_ms else None,
            mppi_solve_over20_frac=round(float(np.mean(np.asarray(self.solve_ms) > 20.0)), 4) if self.solve_ms else None,
            body_clear_min_m=round(self.body_min, 3),
            body_clear_p10_m=round(float(np.percentile(self.body_clears, 10)), 3) if self.body_clears else None,
            body_touch_frac=round(self.body_touch_n / max(1, len(self.body_clears)), 4),
            wall_hits=self.wall_hits,
            wall_contact_frac=round(self.wall_contact_n / max(1, self.wall_contact_total), 4),
            steer_jitter=round(float(np.sqrt(np.mean(np.diff(st) ** 2))), 4),
            yawrate_jitter=round(float(np.sqrt(np.mean(np.diff(yr) ** 2))), 4),
            ref_err_p95=round(float(np.nanpercentile(e, 95)), 4),
            wrong_way_s=round(self.wrong_way_s, 2),
            ref_err_mean=round(float(np.nanmean(e)), 4),
            ref_err_max=round(float(np.nanmax(e)), 4),
            on_mu_low=round(self.on_mu_low / max(1, self.n_pose), 4),
            on_rough=round(self.on_rough / max(1, self.n_pose), 4),
            straddle=round(self.straddle / max(1, self.n_pose), 4),
            plan_valid=round(self.plan_ok / max(1, self.plan_n), 3),
            data_health=round(float(np.nanmean(h)), 3),
            speed_mean=round(float(v.mean()), 3),
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--laps', type=float, default=3.0)
    ap.add_argument('--timeout', type=float, default=180.0)
    ap.add_argument('--warmup', type=float, default=4.0)
    ap.add_argument('--no-divider', action='store_true',
                    help='⑤狭い道の中央仕切りを外した条件 (比較検証用。予選でも仕切りはある)')
    ap.add_argument('--no-shortcut', action='store_true',
                    help='②坂道ショートカットを使わない外周経路 (全長が違う)')
    ap.add_argument('--out', default='/tmp/bench_run.json')
    ap.add_argument('--route-name', default='', help='周回計数に使う参照線の名前 (空なら shortcut / outer)')
    ap.add_argument('--route-file', default='route.yaml', help='周回計数に使う参照線 (profile:=attack なら route_attack.yaml)')
    a = ap.parse_args()

    rclpy.init()
    n = BenchEval(a.laps, a.warmup, not a.no_divider, not a.no_shortcut, route_file=a.route_file, route_name=a.route_name)
    t_end = time.monotonic() + a.timeout
    while rclpy.ok() and time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.finished_t is not None:
            break
    res = n.result()
    with open(a.out, 'w') as f:
        json.dump(res, f, ensure_ascii=False)
    print(json.dumps(res, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
