#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""推定ラップタイムを直接最小にする参照線 (G0 ①。min_curvature_qp の「曲率重み反復」の置き換え)。

min_curvature_qp.py の第 1 版で分かったこと (2026-09-26 未明):
  - 純粋な最小曲率は線を幅いっぱいに広げて 3 m 長くし、推定ラップは 11.0 → 11.5 s と悪化する。
    この車 (a_acc 2.4 m/s²・v_max 3.0) では曲率より経路長が効く区間が多い。
  - 速度で曲率の重みを反復すると発散した (事前項が元の線でなく直前の線に掛かる、長さの項が無い)。
⇒ 目的関数を speed_profile のラップタイム (点質量 forward–backward) そのものにし、横オフセット α を
   周期スプライン (節 K 個) で持って L-BFGS-B で最小化する。箱 (壁余裕 0.30 m・滑り板・でこぼこ・坂道の
   直角横断) は min_curvature_qp.bounds を使い、α を箱へ切り詰めて評価する。非凸だが 1 分で解ける。

  OMP_NUM_THREADS=1 nice -n 10 python3 tools/laptime_line_opt.py --route scratchpad/routes/route_s1234.yaml \
      --out scratchpad/routes/route_lt.yaml
"""
import argparse
import os
import sys
import time

import numpy as np
import yaml
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import min_curvature_qp as q   # noqa: E402
import speed_profile as sp     # noqa: E402
import make_route as mr        # noqa: E402
import course                  # noqa: E402


def periodic_interp(theta, N):
    K = len(theta)
    xs = np.arange(N) * K / N                  # 節の座標 [0, K)
    th = np.concatenate([theta, theta[:1]])
    return np.interp(xs, np.arange(K + 1), th)


class Problem:
    def __init__(self, base_pts, ds, params, a_acc, a_dec, ay, v_max, K, window_m, kmax=0.0, clear_add=0.0):
        self.ds, self.a_acc, self.a_dec, self.ay, self.v_max, self.window = ds, a_acc, a_dec, ay, v_max, window_m
        self.kmax = kmax
        self.pts, self.s, self.L = sp.resample_closed(base_pts, ds)
        self.N = len(self.pts)
        self.n = q.normals(self.pts)
        segs, clear = q.build_obstacles()
        self.lo, self.hi = q.bounds(self.pts, self.n, segs, clear + clear_add, 1.2)
        walls = np.asarray(course.WALLS_M, dtype=np.float64)
        dl, dr = sp.corridor(self.pts, walls)
        self.f, self.zones = sp.zone_factors(self.pts, dl, dr, params)
        self.K = K
        self.n_eval = 0

    def line(self, theta):
        alpha = np.clip(periodic_interp(theta, self.N), self.lo, self.hi)
        return self.pts + alpha[:, None] * self.n, alpha

    def lap(self, theta):
        self.n_eval += 1
        qpts, _ = self.line(theta)
        pts, s, L = sp.resample_closed(qpts, self.ds)
        k = sp.curvature(pts, self.ds, self.window)
        # 路面係数は元の線の弧長比で写す (横に動いても区間はほぼ同じ)
        f = np.interp(np.linspace(0, 1, len(pts), endpoint=False), np.linspace(0, 1, self.N, endpoint=False), self.f)
        v_lim = np.minimum(self.v_max, np.sqrt(self.ay / np.maximum(np.abs(k), 1e-6))) * f
        if self.kmax > 0.0:                       # 車の曲率上限を超える区間は這う速度 (線を押し下げる圧力になる)
            v_lim = np.where(np.abs(k) > self.kmax, np.minimum(v_lim, sp.V_INFEASIBLE), v_lim)
        v = sp.forward_backward(v_lim, self.ds, self.a_acc, self.a_dec)
        return sp.lap_time(v, self.ds)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ds', type=float, default=0.10)
    ap.add_argument('--knots', type=int, default=48)
    ap.add_argument('--window', type=float, default=0.30)
    ap.add_argument('--preset', choices=sorted(sp.PRESETS), default='sim')
    ap.add_argument('--maxiter', type=int, default=150)
    ap.add_argument('--ay', type=float)
    ap.add_argument('--vmax', type=float)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--restarts', type=int, default=1, help='ランダム初期値からのやり直し回数 (非凸対策)')
    ap.add_argument('--method', choices=('lbfgs', 'powell'), default='powell')
    ap.add_argument('--init', default='', help='初期値にする route.yaml (元の線の法線へ射影して α にする)')
    ap.add_argument('--kmax', type=float, default=0.0, help='車の曲率上限 [1/m] (TT-02 1.74)')
    ap.add_argument('--clear-add', type=float, default=0.0, help='壁・板からの余裕の上乗せ [m]')
    ap.add_argument('--slope-hold', type=float, default=None, help='②坂道の上下で線を固定する長さ [m] (既定 0.55。TT-02 の R 0.58 が入らないとき短くして試す)')
    a = ap.parse_args()

    with open(sp.PLANNING_YAML) as fh:
        params = yaml.safe_load(fh)['mppi_controller']['ros__parameters']
    a_acc, a_dec = sp.PRESETS[a.preset]
    ay = a.ay if a.ay is not None else float(params['ay_limit'])
    v_max = a.vmax if a.vmax is not None else float(params['v_max'])

    base = sp.load_route(a.route)
    if a.slope_hold is not None:
        q.SLOPE_HOLD = a.slope_hold
    P = Problem(base, a.ds, params, a_acc, a_dec, ay, v_max, a.knots, a.window, kmax=a.kmax, clear_add=a.clear_add)
    t_base = P.lap(np.zeros(a.knots))
    print(f'元の線 {os.path.relpath(a.route)}: 1 周 {P.L:.2f} m 推定ラップ {t_base:.3f} s  (N {P.N}, 節 {a.knots}, '
          f'箱の幅 中央値 {np.median(P.hi - P.lo):.2f} m)')
    rng = np.random.default_rng(a.seed)
    best = (t_base, np.zeros(a.knots))
    theta0 = np.zeros(a.knots)
    if a.init:
        ipts = sp.load_route(a.init)
        alpha0 = np.zeros(P.N)
        for i, (p, nn) in enumerate(zip(P.pts, P.n)):
            d = ipts - p
            j = int(np.argmin(np.hypot(d[:, 0], d[:, 1])))
            alpha0[i] = float(d[j] @ nn)
        idx = (np.arange(a.knots) * P.N / a.knots).astype(int)
        theta0 = np.clip(alpha0[idx], -1.2, 1.2)
        print(f'初期値 {os.path.relpath(a.init)}: ラップ {P.lap(theta0):.3f} s  |α| max {np.abs(theta0).max():.2f}')
    t0 = time.time()
    for r in range(a.restarts):
        x0 = theta0 if r == 0 else theta0 + rng.uniform(-0.3, 0.3, a.knots)
        if a.method == 'powell':
            res = minimize(P.lap, x0, method='Powell', bounds=[(-1.2, 1.2)] * a.knots,
                           options=dict(maxiter=a.maxiter, xtol=1e-3, ftol=1e-5))
        else:
            res = minimize(P.lap, x0, method='L-BFGS-B', bounds=[(-1.2, 1.2)] * a.knots,
                           options=dict(maxiter=a.maxiter, eps=2e-3, ftol=1e-7))
        print(f'  試行 {r + 1}: ラップ {res.fun:.3f} s  ({res.nit} 反復, 評価 {P.n_eval} 回, {time.time() - t0:.0f} s)')
        if res.fun < best[0]:
            best = (res.fun, res.x.copy())
    qpts, alpha = P.line(best[1])
    print(f'最良 {best[0]:.3f} s (元 {t_base:.3f}, −{t_base - best[0]:.3f} s/周)  |α| 中央値 {np.median(np.abs(alpha)):.2f} max {np.abs(alpha).max():.2f}')

    fin = mr.smooth(mr.resample([tuple(p) for p in qpts], 0.06), iters=6, w=0.2)
    fin, n_pushed, clr_before = mr.push_off_walls(fin, min_clear=mr.MIN_ROUTE_CLEAR + a.clear_add)
    fin = np.asarray(mr.resample(fin, 0.06))
    clr = mr.min_wall_clearance([tuple(p) for p in fin])
    q.write_route(a.route, a.out, fin)
    r = sp.analyze(a.out, a_acc, a_dec, ay, v_max, params)
    print(f'書き出し {a.out}: {len(fin)} 点 全長 {r["L"]} m  壁余裕 min {clr:.3f} m (押し戻し {n_pushed} 点, 前 {clr_before:.3f})  '
          f'滑り板の上 {q.on_plate_frac(fin) * 100:.1f} %')
    print(f'  推定ラップ {r["lap_s"]} s  R_min 全周 {r["R_min_all"]} / 律速 {r["R_min_limiting"]} m')
    for c in sorted(r['corners'], key=lambda c: -c['t_loss_s'])[:6]:
        print(f'    s {c["s"]:6.2f} ({c["x"]:5.2f},{c["y"]:5.2f}) R {c["R"]:.3f} v {c["v_apex"]:.2f} v_PP {c["v_pp_geom"]:.2f} loss {c["t_loss_s"]:.3f} {c["zone"]}')


if __name__ == '__main__':
    main()
