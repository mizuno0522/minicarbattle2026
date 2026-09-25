#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
走行ゼロの閉ループ単体ハーネス (検証の規律・3段の漏斗の段1)。

シミュレータ (vehicle_sim) を起動せずに、追従器だけを閉ループで回す。
1 本数秒なので、掃引と採否の判定はここで行う。3周走行の bench は
「悪化していないこと」の確認だけに使う (D4c の前例: 実走では判定できない)。

  python3 tools/mppi_isolated.py                     # MPPI vs Pure Pursuit
  python3 tools/mppi_isolated.py --follower mppi     # MPPI だけ
  python3 tools/mppi_isolated.py --seeds 3 --steps 2400
  python3 tools/mppi_isolated.py --json out.json

プラント (★ここにアクチュエータを必ず入れる。最大の教訓):
  - 30 Hz・運動学自転車モデル
  - 指令は 1 周期遅れで届く (制御周期ぶんのむだ時間)
  - 舵: 実現率 × 指令 → 一次遅れ τ → レート上限
  - 速度: モーター律速の加速度上限で目標速度へ追従
  遅れの無いプラントでは ld 下限 (ld ≥ √2·T_d·V/m) の検証が成立しない。

走路: config/route.yaml の参照線 (522点/30.912m) に ±corridor の壁を
置いた仮想コース。SDF は実機と同じ 0.05 m 格子 + 距離変換で作る。

指標 (平均だけを見ない・飽和した指標は捨てる):
  cte_p50 / cte_p95 / cte_max / head_p95 / jitter=RMS(diff(δ)) /
  v_mean / lap_time 相当 / solve_ms p50/p95 / N_eff / lost
集約: seeds ≥ 2 で回し、seed 間の中央値を取る。
"""

import argparse
import json
import math
import os
import statistics
import sys
import time

import numpy as np
import cv2
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
WS = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_control', 'scripts'))
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_sim', 'scripts'))
import mppi_core  # noqa: E402
import course as course_mod  # noqa: E402  (実コースの壁 39 線分)

ROUTE_FILE = os.path.join(WS, 'src', 'minicar_planning', 'config',
                          'route.yaml')

# 格子は実機の /fusion/local_map と同じ諸元 (56×48 / 0.05 m, x∈[-0.3,2.5])
GRID_NX, GRID_NY, GRID_RES = 56, 48, 0.05
GRID_X0, GRID_Y0 = -0.30, -1.20


# ---------------------------------------------------------------------
# 走路
# ---------------------------------------------------------------------
class Track:
    """route.yaml の参照線と、実コースの壁 (course.WALLS_M の 39 線分)。

    壁を「参照線 ±half_width のオフセット」で作ってはいけない:
    ヘアピン (ルート曲率 |k| ≈ 6) では内側オフセットが自己交差して
    通れない偽の壁になる (実測でロストの主因だった)。実コースの
    八角コーナーはそこだけ広いので、実際の壁を使う。
    rotate/mirror/shift は不変量試験 (回転・鏡映・平行移動) 用。
    """

    def __init__(self, route_name='shortcut', half_width=0.30,
                 rotate_rad=0.0, mirror=False, shift_xy=(0.0, 0.0),
                 narrow_divider=True):     # 仕切りは予選でも設置 (△3 p.30-31)
        with open(ROUTE_FILE) as f:
            data = yaml.safe_load(f)
        pts = np.asarray(data[route_name]['waypoints'], dtype=np.float64)
        walls = np.asarray(course_mod.WALLS_M, dtype=np.float64)
        if not narrow_divider:
            walls = np.delete(walls, course_mod.NARROW_DIVIDER_INDEX, axis=0)
        wall_pts = self._densify_segments(walls, 0.02)
        if mirror:
            pts = pts.copy()
            pts[:, 1] = -pts[:, 1]
            pts = pts[::-1].copy()   # 向きを保つ (鏡映で周回方向が反転する)
            wall_pts = wall_pts.copy()
            wall_pts[:, 1] = -wall_pts[:, 1]
        if rotate_rad != 0.0:
            c, s = math.cos(rotate_rad), math.sin(rotate_rad)
            R = np.array([[c, s], [-s, c]])
            pts = pts @ R
            wall_pts = wall_pts @ R
        pts = pts + np.asarray(shift_xy)
        wall_pts = wall_pts + np.asarray(shift_xy)
        self.pts = pts
        seg = np.diff(pts, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.total = float(self.cum[-1])
        self.half_width = half_width
        self._wall_dense = wall_pts

    @staticmethod
    def _densify_segments(segments, step):
        out = []
        for x0, y0, x1, y1 in segments:
            d = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(d / step))
            for k in range(n + 1):
                out.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
        return np.asarray(out)

    def nearest_s(self, x, y, s_prev=None, window=2.0):
        p = np.array([x, y])
        a, b = self.pts[:-1], self.pts[1:]
        ab = b - a
        L2 = np.maximum(1e-9, (ab * ab).sum(axis=1))
        t = np.clip(((p - a) * ab).sum(axis=1) / L2, 0.0, 1.0)
        proj = a + t[:, None] * ab
        dist = np.hypot(proj[:, 0] - x, proj[:, 1] - y)
        if s_prev is not None:
            ds = np.abs(((self.cum[:-1] - s_prev + self.total / 2)
                         % self.total) - self.total / 2)
            dist = np.where(ds < window, dist, np.inf)
        i = int(np.argmin(dist))
        return self.cum[i] + t[i] * self.seg_len[i], float(dist[i])

    def point_at(self, s):
        s = s % self.total
        i = int(np.searchsorted(self.cum, s) - 1)
        i = max(0, min(i, len(self.seg_len) - 1))
        t = (s - self.cum[i]) / max(1e-9, self.seg_len[i])
        p = self.pts[i] + (self.pts[i + 1] - self.pts[i]) * t
        return float(p[0]), float(p[1])

    def curvature_at(self, s, ds=0.30):
        x0, y0 = self.point_at(s - ds)
        x1, y1 = self.point_at(s)
        x2, y2 = self.point_at(s + ds)
        a1 = math.atan2(y1 - y0, x1 - x0)
        a2 = math.atan2(y2 - y1, x2 - x1)
        dth = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
        return dth / max(1e-6, ds)

    def body_reference(self, x, y, yaw, s0, preview=2.5, step=0.15,
                       smooth_window=5):
        """
        route_guide と同じ形の車体座標参照線。

        smooth_window: プレビュー点列の移動平均窓。ルートの折れ点
        (八角コーナー頂点, 曲率スパイク |k|≈6 > 車の 2.13) をそのまま
        参照にすると、最近傍射影の e・Δψ が頂点近傍で不連続になり
        コストが暴れる。窓 5 (0.6 m 幅) で車が実際に描ける線に丸める。
        """
        c, s = math.cos(-yaw), math.sin(-yaw)
        pts = []
        for k in range(int(preview / step) + 1):
            gx, gy = self.point_at(s0 + k * step)
            dx, dy = gx - x, gy - y
            pts.append((dx * c - dy * s, dx * s + dy * c))
        if smooth_window > 1:
            arr = np.asarray(pts)
            half = smooth_window // 2
            sm = np.empty_like(arr)
            for i in range(len(arr)):
                lo, hi = max(0, i - half), min(len(arr), i + half + 1)
                sm[i] = arr[lo:hi].mean(axis=0)
            pts = [tuple(p) for p in sm]
        return pts

    def body_sdf(self, x, y, yaw):
        """車体座標の占有格子 → SDF (sensor_fusion + EDT 相当)。"""
        c, s = math.cos(-yaw), math.sin(-yaw)
        w = self._wall_dense
        bx = (w[:, 0] - x) * c - (w[:, 1] - y) * s
        by = (w[:, 0] - x) * s + (w[:, 1] - y) * c
        i = ((bx - GRID_X0) / GRID_RES).astype(np.int64)
        j = ((by - GRID_Y0) / GRID_RES).astype(np.int64)
        ok = (i >= 0) & (i < GRID_NX) & (j >= 0) & (j < GRID_NY)
        free = np.ones((GRID_NX, GRID_NY), dtype=np.uint8)
        free[i[ok], j[ok]] = 0
        pad = np.zeros((GRID_NX + 2, GRID_NY + 2), np.uint8)
        pad[1:-1, 1:-1] = free
        dist = cv2.distanceTransform(pad, cv2.DIST_L2, 3)[1:-1, 1:-1]
        return dict(dist=np.asarray(dist, np.float64) * GRID_RES,
                    x0=GRID_X0, y0=GRID_Y0, res=GRID_RES)


# ---------------------------------------------------------------------
# プラント
# ---------------------------------------------------------------------
class Plant:
    """運動学自転車 + アクチュエータ (実現率・一次遅れ・レート上限)。"""

    def __init__(self, x, y, yaw, v=0.0, wheelbase=0.210,
                 steer_realization=1.0, steer_tau=0.06, steer_rate=6.0,
                 accel_max=2.4, decel_max=4.0, delay_steps=1):
        self.x, self.y, self.yaw, self.v = x, y, yaw, v
        self.steer_real = 0.0
        self.L = wheelbase
        self.rho = steer_realization
        self.tau = steer_tau
        self.rate = steer_rate
        self.acc = accel_max
        self.dec = decel_max
        # むだ時間: 指令は delay_steps 周期遅れで届く
        self._queue = [(0.0, 0.0)] * max(0, delay_steps)

    def step(self, steer_cmd, speed_cmd, dt):
        self._queue.append((steer_cmd, speed_cmd))
        steer_cmd, speed_cmd = self._queue.pop(0)
        tgt = self.rho * steer_cmd
        d = (tgt - self.steer_real) * min(1.0, dt / max(1e-3, self.tau))
        lim = self.rate * dt
        self.steer_real += max(-lim, min(lim, d))
        dv = speed_cmd - self.v
        dv = max(-self.dec * dt, min(self.acc * dt, dv))
        self.v = max(0.0, self.v + dv)
        self.yaw += self.v * math.tan(self.steer_real) / self.L * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt


# ---------------------------------------------------------------------
# 速度計画 (M1: 摩擦円と路面だけ。幾何の項は存在しない)
# ---------------------------------------------------------------------
def friction_speed(curv, ay_limit=7.17, v_max=1.74, k_vehicle=2.13):
    """
    摩擦円 + 実現可能性。参照曲率が車の最大曲率 k_vehicle を超える区間
    (八角コーナーの頂点など) は、どの速度でも線形には追従できない。
    膨らみ量は速度に比例するので min(1, k_vehicle/k) で減速する。
    """
    k = abs(curv)
    v = v_max
    if k > 1e-3:
        v = min(v, math.sqrt(ay_limit / k))
        if k > k_vehicle:
            v *= k_vehicle / k
    return v


def profile_speed(track, s, ay_limit=7.17, v_max=1.74, brake=2.5,
                  lookahead=2.5, step=0.15):
    """
    制動込みの目標速度。前方の各点の摩擦上限に、そこまでに減速が
    間に合う速度 √(v_k² + 2·a·d) を重ねて最小を取る。
    1 点先読みだと「コーナーの向こうの直線」を見て加速したまま
    ヘアピンに突入する (実測でロストの片翼)。
    """
    v = friction_speed(track.curvature_at(s), ay_limit, v_max)
    d = step
    while d <= lookahead:
        vk = friction_speed(track.curvature_at(s + d), ay_limit, v_max)
        v = min(v, math.sqrt(vk * vk + 2.0 * brake * d))
        d += step
    return v


class SpeedProfile:
    """全周の速度プロファイル (摩擦円 + 後ろ向き制動パス)。O(n) で 1 回。"""

    def __init__(self, track, ay_limit=7.17, v_max=1.74, brake=2.5,
                 ds=0.05):
        n = int(track.total / ds)
        self.ds = track.total / n
        v = np.array([friction_speed(track.curvature_at(i * self.ds),
                                     ay_limit, v_max) for i in range(n)])
        # 周回 2 周ぶんの後ろ向きパス (継ぎ目をまたいで制動を伝播させる)
        for _ in range(2):
            for i in range(n - 1, -1, -1):
                j = (i + 1) % n
                v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2.0 * brake * self.ds))
        self.v = v
        self.total = track.total

    def at(self, s):
        return float(self.v[int((s % self.total) / self.ds) % len(self.v)])

    def horizon(self, s, n_steps, arc_step, arc_step2=0.0, n_steps1=0):
        """
        地平の目標速度列。s からの「区間最小 (running min)」を使う。
        arc_step2 > 0 かつ n_steps1 > 0 なら二段の刻み (ソルバの arc_step2_m / n_steps1 と揃える)。

        素朴に prof(s + 0.1·n) を引くと、ヘアピン頂点で車の s が進まない
        (横に膨らんでいる) 間に「頂点はもう過ぎた」扱いになり、コーナーの
        途中で加速目標が入って吹き飛ぶ (実測でロストの決定打)。区間最小なら
        実際に s が頂点を越えるまで加速目標にならない。
        """
        out = np.empty(n_steps)
        vmin = self.at(s)
        n1 = n_steps1 if (arc_step2 > 0.0 and n_steps1 > 0) else n_steps
        d = 0.0
        for k in range(n_steps):
            d += arc_step if k < n1 else arc_step2
            vmin = min(vmin, self.at(s + d))
            out[k] = vmin
        return out


# ---------------------------------------------------------------------
# 追従器 2 種
# ---------------------------------------------------------------------
class MppiFollower:
    name = 'mppi'

    def __init__(self, seed=0, params=None, rivals_fn=None):
        self.seed = seed
        self.params = dict(params or {})
        self.u_nom = None
        self.rivals_fn = rivals_fn
        self.neffs = []

    def __call__(self, plant, ref, sdf, v_tgt, k_step):
        rivals = self.rivals_fn(plant) if self.rivals_fn else None
        res = mppi_core.solve((plant.steer_real, plant.v), ref, sdf,
                              params=self.params, u_nom=self.u_nom,
                              rivals=rivals, v_target=v_tgt,
                              seed=self.seed * 100003 + k_step)
        return self._finish(res)

    def _finish(self, res):
        if res is None:
            return 0.0, 0.0
        self.u_nom = res.u_nom
        self.neffs.append(res.n_eff)
        return res.steer_rad, res.speed_mps


class PurePursuitFollower:
    """縮退運転と同じ設計 (ld = 0.55 + 0.26 v)。幾何上限つき。"""
    name = 'pp'

    def __init__(self, ld0=0.55, ld_gain=0.26, wheelbase=0.210,
                 max_steer=0.42, e_max=0.195, geom_limit=True):
        self.ld0, self.gain = ld0, ld_gain
        self.L, self.max_steer = wheelbase, max_steer
        self.e_max = e_max
        self.geom_limit = geom_limit

    def __call__(self, plant, ref, sdf, v_tgt, k_step):
        ld = self.ld0 + self.gain * plant.v
        tx, ty = ref[-1]
        for x, y in ref:
            if math.hypot(x, y) >= ld:
                tx, ty = x, y
                break
        d = max(0.05, math.hypot(tx, ty))
        alpha = math.atan2(ty, tx)
        steer = math.atan2(2.0 * self.L * math.sin(alpha), d)
        steer = max(-self.max_steer, min(self.max_steer, steer))
        if self.geom_limit:
            # 幾何由来の上限 V ≤ (√(8·R·e_max) − ld0) / ld_gain (M1)。
            # これを外すと PP は追従誤差を吹かして走る (v1 の穴の再現)。
            k = abs(_ref_curv(ref))
            if k > 1e-3:
                r = 1.0 / k
                v_g = (math.sqrt(8.0 * r * self.e_max) - self.ld0) / self.gain
                v_tgt = min(v_tgt, max(0.3, v_g))
        return steer, v_tgt


def _ref_curv(ref):
    if len(ref) < 5:
        return 0.0
    (x1, y1), (x2, y2), (x3, y3) = ref[0], ref[len(ref) // 2], ref[-1]
    a1 = math.atan2(y2 - y1, x2 - x1)
    a2 = math.atan2(y3 - y2, x3 - x2)
    dth = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
    return dth / max(0.1, math.hypot(x3 - x1, y3 - y1))


# ---------------------------------------------------------------------
# 閉ループ 1 本
# ---------------------------------------------------------------------
def run_episode(follower, track, steps=1200, hz=30.0, s_start=0.0,
                v_target_fn=None, cte_lost=0.6, record=None,
                speed=None, plant_kw=None):
    """speed: dict(ay_limit, v_max, brake) で速度プロファイルを変える (G0 ③: 高速前提の掃引)。
    plant_kw: Plant の追加引数 (accel_max / decel_max など)。"""
    dt = 1.0 / hz
    x0, y0 = track.point_at(s_start)
    x1, y1 = track.point_at(s_start + 0.1)
    yaw0 = math.atan2(y1 - y0, x1 - x0)
    plant = Plant(x0, y0, yaw0, v=0.3, **(plant_kw or {}))
    s_prev = s_start
    if v_target_fn is None:
        prof = SpeedProfile(track, **(speed or {}))
        # MPPI には地平プロファイル (N,)、PP にはスカラを渡す
        if isinstance(follower, MppiFollower):
            pm = dict(mppi_core.DEFAULT_PARAMS)
            pm.update(follower.params)
            v_target_fn = lambda s: prof.horizon(s, int(pm['n_steps']), float(pm['arc_step_m']),
                                                 float(pm['arc_step2_m']), int(pm['n_steps1']))
        else:
            v_target_fn = lambda s: prof.at(s)

    ctes, heads, steers, vs, solve_ms = [], [], [], [], []
    lost = False
    s_travel = 0.0
    for k in range(steps):
        s, dist = track.nearest_s(plant.x, plant.y, s_prev)
        ds = ((s - s_prev + track.total / 2) % track.total) - track.total / 2
        s_travel += max(0.0, ds)
        s_prev = s
        ref = track.body_reference(plant.x, plant.y, plant.yaw, s)
        sdf = track.body_sdf(plant.x, plant.y, plant.yaw)
        v_tgt = v_target_fn(s)
        t0 = time.perf_counter()
        steer, speed = follower(plant, ref, sdf, v_tgt, k)
        solve_ms.append((time.perf_counter() - t0) * 1e3)
        plant.step(steer, speed, dt)
        # 記録: 符号付き cte と方位誤差
        e, dpsi = _pose_err(track, plant, s)
        ctes.append(e)
        heads.append(dpsi)
        steers.append(steer)
        vs.append(plant.v)
        if record is not None:
            record.append((plant.x, plant.y, plant.yaw, plant.v, steer, e))
        if abs(e) > cte_lost:
            lost = True
            break

    ctes = np.abs(np.asarray(ctes))
    heads = np.abs(np.asarray(heads))
    steers = np.asarray(steers)
    return dict(
        follower=follower.name,
        cte_p50=float(np.percentile(ctes, 50)),
        cte_p95=float(np.percentile(ctes, 95)),
        cte_max=float(ctes.max()),
        head_p95=float(np.percentile(heads, 95)),
        jitter=float(np.sqrt(np.mean(np.diff(steers) ** 2)))
        if len(steers) > 1 else 0.0,
        v_mean=float(np.mean(vs)),
        dist_m=round(s_travel, 3),
        laps=round(s_travel / track.total, 3),
        solve_ms_p50=float(np.percentile(solve_ms, 50)),
        solve_ms_p95=float(np.percentile(solve_ms, 95)),
        n_eff_med=float(statistics.median(follower.neffs))
        if getattr(follower, 'neffs', None) else None,
        lost=bool(lost),
        steps=len(steers),
    )


def _pose_err(track, plant, s):
    gx, gy = track.point_at(s)
    x2, y2 = track.point_at(s + 0.05)
    psi = math.atan2(y2 - gy, x2 - gx)
    nx, ny = -math.sin(psi), math.cos(psi)
    e = (plant.x - gx) * nx + (plant.y - gy) * ny
    dpsi = math.atan2(math.sin(plant.yaw - psi), math.cos(plant.yaw - psi))
    return e, dpsi


def median_of_seeds(follower_ctor, track, seeds, **kw):
    runs = [run_episode(follower_ctor(sd), track, **kw) for sd in seeds]
    keys = [k for k, v in runs[0].items()
            if isinstance(v, (int, float)) and not isinstance(v, bool)]
    out = {k: round(statistics.median([r[k] for r in runs
                                       if r[k] is not None]), 4)
           for k in keys if any(r[k] is not None for r in runs)}
    out['follower'] = runs[0]['follower']
    out['lost_any'] = any(r['lost'] for r in runs)
    return out, runs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--follower', default='both',
                    choices=['both', 'mppi', 'pp'])
    ap.add_argument('--steps', type=int, default=1200)
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--route', default='shortcut')
    ap.add_argument('--half-width', type=float, default=0.30)
    ap.add_argument('--json', default='')
    # --- G0 ③ (2026-09-26): 速度の前提とソルバ設定を外から変える ---
    ap.add_argument('--vmax', type=float, default=1.74, help='速度プロファイルの上限 [m/s]')
    ap.add_argument('--ay', type=float, default=7.17, help='横加速度の上限 [m/s²]')
    ap.add_argument('--brake', type=float, default=2.5, help='速度プロファイルの制動 [m/s²]')
    ap.add_argument('--plant-acc', type=float, default=2.4, help='プラントの加速上限 [m/s²]')
    ap.add_argument('--plant-dec', type=float, default=4.0, help='プラントの減速上限 [m/s²]')
    ap.add_argument('--param', action='append', default=[],
                    help='mppi_core のパラメータ上書き key=val (例 n_steps=25 arc_step2_m=0.30 n_steps1=8 cost_decay=0.9)')
    a = ap.parse_args()

    track = Track(a.route, half_width=a.half_width)
    seeds = list(range(a.seeds))
    results = {}
    params = {}
    for kv in a.param:
        k, v = kv.split('=', 1)
        params[k] = int(v) if isinstance(mppi_core.DEFAULT_PARAMS.get(k, 0.0), int) and '.' not in v else float(v)
    params.setdefault('v_max_mps', max(a.vmax, mppi_core.DEFAULT_PARAMS['v_max_mps']))
    speed = dict(ay_limit=a.ay, v_max=a.vmax, brake=a.brake)
    plant_kw = dict(accel_max=a.plant_acc, decel_max=a.plant_dec)
    kw = dict(steps=a.steps, speed=speed, plant_kw=plant_kw)

    if a.follower in ('both', 'mppi'):
        med, _ = median_of_seeds(lambda sd: MppiFollower(seed=sd, params=params),
                                 track, seeds, **kw)
        results['mppi'] = med
    if a.follower in ('both', 'pp'):
        med, _ = median_of_seeds(lambda sd: PurePursuitFollower(),
                                 track, seeds, **kw)
        results['pp'] = med

    for name, r in results.items():
        print(f"[{name}]  cte p50/p95/max = {r['cte_p50']:.3f}/"
              f"{r['cte_p95']:.3f}/{r['cte_max']:.3f} m  "
              f"head p95 = {r['head_p95']:.3f} rad  "
              f"jitter = {r['jitter']:.4f}  v_mean = {r['v_mean']:.2f} m/s  "
              f"周回 {r['laps']:.2f}  solve p50/p95 = "
              f"{r['solve_ms_p50']:.1f}/{r['solve_ms_p95']:.1f} ms  "
              + (f"N_eff {r['n_eff_med']:.0f}  " if r.get('n_eff_med') else '')
              + f"lost={r['lost_any']}")
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(results, f, ensure_ascii=False, indent=2)
        print(f"→ {a.json}")


if __name__ == '__main__':
    main()
