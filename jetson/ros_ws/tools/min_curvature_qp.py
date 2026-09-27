#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最小曲率 QP による参照線の候補 (G0 ① 第 1 版。走行ゼロ・秒で解ける凸問題)。

参照線の各点 i に横オフセット α_i (左法線方向) を置き、新しい線 q_i = p_i + α_i n_i の
曲率 (二階差分) の重み付き二乗和を最小化する。拘束は箱 (α の上下限):
  - 実コースの壁 (course.WALLS_M、⑤仕切りあり) から 0.30 m (M4 規律「余裕は参照線で作る」)
  - ④滑り板・⑦でこぼこ道は仮想の壁として扱う (線がその上を通らない)。②坂道は設計どおり
    直角に横断する区間を固定する (α ≈ 0)
  - 通路が狭くて 0.30 m × 2 が取れない所は元の線を動かさない
線を動かすと法線と通路が変わるので、外側で数回 (解く→線を作り直す→通路を測り直す) 繰り返す。

曲率の重み: speed_profile の速度で「遅い所ほど重く」して 5〜10 回反復すると、ラップタイムで
効く区間の曲率が優先して下がる (--weight-iters)。0 なら素の最小曲率。

  python3 tools/min_curvature_qp.py --out scratchpad/routes/route_qp0.yaml --weight-iters 0
  python3 tools/min_curvature_qp.py --out scratchpad/routes/route_qp5.yaml --weight-iters 5
出力は make_route.py と同じ書式の route.yaml (shortcut を置き換え、outer は元のまま)。
最後に make_route.push_off_walls で壁余裕 0.30 m を保証し、滑り板の上を通っていないかを数える。
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml
from scipy.optimize import lsq_linear

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_sim', 'scripts'))
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_planning', 'scripts'))
sys.path.insert(0, HERE)
import course                    # noqa: E402
import make_route as mr          # noqa: E402
import speed_profile as sp       # noqa: E402

AREA = {n: (x0, y0, x1, y1) for n, x0, y0, x1, y1 in course.GIMMICK_AREAS}
CLEAR_WALL = mr.MIN_ROUTE_CLEAR          # 0.30 m
CLEAR_PLATE = 0.22                       # ④滑り板の縁からの余裕 (make_route は 0.19〜0.30)
CLEAR_ROUGH = 0.30
SLOPE_HOLD = 0.55                        # ②坂道の上下で直進する長さ (make_route.SLOPE_APPROACH)


def rect_edges(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def build_obstacles():
    """(線分 (N,4), 各線分の余裕 (N,))"""
    segs = list(course.WALLS_M)
    clear = [CLEAR_WALL] * len(segs)
    for name, c in (('MU_LOW', CLEAR_PLATE), ('ROUGH', CLEAR_ROUGH)):
        e = rect_edges(*AREA[name])
        segs += e
        clear += [c] * len(e)
    return np.asarray(segs, dtype=np.float64), np.asarray(clear)


def ray_hit(segs, o, d, max_range=3.0):
    """最初に当たる線分までの距離とその index。当たらなければ (max_range, -1)。"""
    a = segs[:, :2]
    e = segs[:, 2:] - a
    den = d[0] * e[:, 1] - d[1] * e[:, 0]
    ok = np.abs(den) > 1e-12
    ao = a - o
    t = np.where(ok, (ao[:, 0] * e[:, 1] - ao[:, 1] * e[:, 0]) / np.where(ok, den, 1.0), np.inf)
    u = np.where(ok, (ao[:, 0] * d[1] - ao[:, 1] * d[0]) / np.where(ok, den, 1.0), -1.0)
    hit = ok & (t > 1e-9) & (u >= 0.0) & (u <= 1.0)
    t = np.where(hit, t, np.inf)
    j = int(np.argmin(t))
    return (float(t[j]), j) if np.isfinite(t[j]) and t[j] <= max_range else (max_range, -1)


def normals(pts):
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    t = nxt - prv
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    return np.stack([-t[:, 1], t[:, 0]], axis=1)


def bounds(pts, n, segs, clear, alpha_max):
    lo = np.zeros(len(pts))
    hi = np.zeros(len(pts))
    sx0, sy0, sx1, sy1 = AREA['SLOPE']
    for i, (p, nn) in enumerate(zip(pts, n)):
        dl, jl = ray_hit(segs, p, +nn)
        dr, jr = ray_hit(segs, p, -nn)
        cl = clear[jl] if jl >= 0 else 0.0
        cr = clear[jr] if jr >= 0 else 0.0
        hi[i] = min(max(dl - cl, 0.0), alpha_max)
        lo[i] = -min(max(dr - cr, 0.0), alpha_max)
        # ②坂道: 直角横断の区間は固定 (箱の上下 SLOPE_HOLD まで)
        if sx0 <= p[0] <= sx1 and (sy0 - SLOPE_HOLD) <= p[1] <= (sy1 + SLOPE_HOLD):
            lo[i], hi[i] = -0.02, 0.02
        if hi[i] < lo[i]:
            lo[i] = hi[i] = 0.0
    return lo, hi


def kappa_closed(q):
    """閉ループ多角形の各点の符号付き曲率 [1/m] (中央差分。κ = (x'y'' − y'x'') / |q'|³)。"""
    nxt = np.roll(q, -1, axis=0)
    prv = np.roll(q, 1, axis=0)
    d1 = 0.5 * (nxt - prv)
    d2 = nxt - 2.0 * q + prv
    sp3 = np.maximum(np.hypot(d1[:, 0], d1[:, 1]), 1e-9) ** 3
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / sp3


def solve_alpha(pts, n, w, lo, hi, lam, ds, prior=0.0, eps=1e-4):
    """min Σ w_i (κ_i(0) + J_i α)² + lam Σ ((α_i − α_{i+1})/ds)²  s.t. lo ≤ α ≤ hi

    κ を α で線形化する (Heilmeier らの最小曲率と同じ形)。κ_j は α_{j−1..j+1} にしか依らない
    帯行列なので、3 点おきにまとめて摂動すれば 3 回の評価でヤコビアンが出る。
    二階差分だけを目的にすると線を縮めるほど値が下がり、内側へ寄って短くなる (第 1 版で実測)。"""
    N = len(pts)
    k0 = kappa_closed(pts)
    J = np.zeros((N, N))
    for g in range(3):
        a = np.zeros(N)
        a[g::3] = eps
        kg = kappa_closed(pts + a[:, None] * n)
        for j in range(N):
            for i in (j - 1, j, j + 1):
                ii = i % N
                if ii % 3 == g:
                    J[j, ii] = (kg[j] - k0[j]) / eps
    sw = np.sqrt(w)[:, None]
    A_k = sw * J
    b_k = -(sw[:, 0] * k0)
    S = np.zeros((N, N))
    for i in range(N):
        S[i, i] = 1.0 / ds
        S[i, (i + 1) % N] = -1.0 / ds
    P = math.sqrt(prior) * np.eye(N)                # 元の線に留まる事前項 prior·α² (曲率の下がらない所を動かさない)
    A = np.vstack([A_k, math.sqrt(lam) * S, P])
    b = np.concatenate([b_k, np.zeros(N), np.zeros(N)])
    hi = np.maximum(hi, lo + 1e-6)          # 箱が潰れた点 (余裕を上乗せしたとき) でも解けるように
    res = lsq_linear(A, b, bounds=(lo, hi), method='bvls', tol=1e-10, max_iter=3000)
    return res.x


def speed_weights(pts, ds, params, a_acc, a_dec, ay, v_max, beta):
    """speed_profile で v(s) を出し、遅い所ほど重く: w = 1 + beta·(v_max/v − 1)"""
    k = sp.curvature(pts, ds, 0.30)
    walls = np.asarray(course.WALLS_M, dtype=np.float64)
    dl, dr = sp.corridor(pts, walls)
    f, _ = sp.zone_factors(pts, dl, dr, params)
    v_lim = np.minimum(v_max, np.sqrt(ay / np.maximum(np.abs(k), 1e-6))) * f
    v = sp.forward_backward(v_lim, ds, a_acc, a_dec)
    w = 1.0 + beta * (v_max / np.maximum(v, 0.2) - 1.0)
    # 少し広げる (前後 0.3 m)
    win = max(int(round(0.30 / ds)) | 1, 1)
    pad = win // 2
    ww = np.concatenate([w[-pad:], w, w[:pad]])
    w = np.convolve(ww, np.ones(win) / win, mode='valid')
    return w, sp.lap_time(v, ds), float(1.0 / np.abs(k).max())


def write_route(base_path, out_path, pts):
    with open(base_path) as f:
        d = yaml.safe_load(f)
    seg = np.hypot(*(np.diff(np.vstack([pts, pts[:1]]), axis=0)).T)
    d['shortcut']['waypoints'] = [[round(float(x), 3), round(float(y), 3)] for x, y in pts]
    d['shortcut']['total_length_m'] = round(float(seg.sum()), 3)
    with open(out_path, 'w') as f:
        f.write('# 大域走路 (ルート)。tools/min_curvature_qp.py が生成した候補 (G0)。手で編集しない。\n')
        yaml.safe_dump(d, f, default_flow_style=None, sort_keys=False)


def on_plate_frac(pts):
    x0, y0, x1, y1 = AREA['MU_LOW']
    inside = (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
    return float(inside.mean())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', default=sp.ROUTE_YAML)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ds', type=float, default=0.10)
    ap.add_argument('--alpha-max', type=float, default=1.2)
    ap.add_argument('--lam', type=float, default=0.02, help='α の平滑化 (隣接差の二乗) の重み')
    ap.add_argument('--outer', type=int, default=3, help='線を作り直して通路を測り直す回数')
    ap.add_argument('--weight-iters', type=int, default=0, help='速度で曲率の重みを反復する回数')
    ap.add_argument('--beta', type=float, default=2.0)
    ap.add_argument('--prior', type=float, default=0.0, help='元の線に留まる重み [1/m²]')
    ap.add_argument('--preset', choices=sorted(sp.PRESETS), default='sim')
    ap.add_argument('--debug', action='store_true')
    ap.add_argument('--kmax', type=float, default=0.0, help='車の曲率上限 [1/m]。超える点の重みを上げて押し下げる')
    ap.add_argument('--kmax-w', type=float, default=20.0, help='上限超えの点の重み')
    ap.add_argument('--clear-add', type=float, default=0.0, help='壁・板からの余裕の上乗せ [m] (TT-02 は半幅 +0.015)')
    a = ap.parse_args()

    with open(sp.PLANNING_YAML) as f:
        params = yaml.safe_load(f)['mppi_controller']['ros__parameters']
    a_acc, a_dec = sp.PRESETS[a.preset]
    ay, v_max = float(params['ay_limit']), float(params['v_max'])
    segs, clear = build_obstacles()
    clear = clear + a.clear_add

    pts0 = sp.load_route(a.route)
    pts, _, L0 = sp.resample_closed(pts0, a.ds)
    w = np.ones(len(pts))
    _, t0, r0 = speed_weights(pts, a.ds, params, a_acc, a_dec, ay, v_max, 0.0)
    print(f'元の線: 1 周 {L0:.2f} m  推定ラップ {t0:.2f} s  R_min {r0:.3f} m  ({len(pts)} 点)')

    rounds = max(a.weight_iters, 1)
    for it in range(rounds):
        if a.weight_iters > 0:
            w, t_prev, _ = speed_weights(pts, a.ds, params, a_acc, a_dec, ay, v_max, a.beta)
        for _ in range(a.outer):
            n = normals(pts)
            lo, hi = bounds(pts, n, segs, clear, a.alpha_max)
            if a.kmax > 0.0:
                kk = np.abs(kappa_closed(pts))
                w = np.where(kk > a.kmax, a.kmax_w * (kk / a.kmax) ** 2, 1.0) * (w / max(1e-9, w.mean()))
            alpha = solve_alpha(pts, n, w, lo, hi, a.lam, a.ds, a.prior)
            if a.debug:
                room = hi - lo
                print(f'    箱: 幅の中央値 {np.median(room):.2f} m, 0 の点 {(room < 1e-6).sum()}/{len(room)}, '
                      f'|α| 中央値 {np.median(np.abs(alpha)):.3f} max {np.abs(alpha).max():.2f}, 上下限に張り付き {((alpha >= hi - 1e-6) | (alpha <= lo + 1e-6)).sum()}')
            q = pts + alpha[:, None] * n
            pts, _, L = sp.resample_closed(q, a.ds)
            w = np.interp(np.linspace(0, 1, len(pts), endpoint=False), np.linspace(0, 1, len(w), endpoint=False), w) \
                if len(w) != len(pts) else w
        _, t, r = speed_weights(pts, a.ds, params, a_acc, a_dec, ay, v_max, 0.0)
        print(f'  反復 {it + 1}: 1 周 {L:.2f} m  推定ラップ {t:.2f} s  R_min {r:.3f} m  |α|max {np.abs(alpha).max():.2f}')

    # 仕上げ: make_route と同じ平滑化・壁余裕の保証・0.06 m 刻み
    fin = mr.smooth(mr.resample([tuple(p) for p in pts], 0.06), iters=6, w=0.2)
    fin, n_pushed, clr_before = mr.push_off_walls(fin, min_clear=mr.MIN_ROUTE_CLEAR + a.clear_add)
    fin = np.asarray(mr.resample(fin, 0.06))
    clr = mr.min_wall_clearance([tuple(p) for p in fin])
    write_route(a.route, a.out, fin)
    r = sp.analyze(a.out, a_acc, a_dec, ay, v_max, params, kmax=a.kmax)
    print(f'書き出し {a.out}: {len(fin)} 点 全長 {r["L"]} m  壁余裕 min {clr:.3f} m (押し戻し {n_pushed} 点, 前 {clr_before:.3f})  '
          f'滑り板の上 {on_plate_frac(fin) * 100:.1f} %')
    print(f'  推定ラップ {r["lap_s"]} s (元 {t0:.2f})  R_min 全周 {r["R_min_all"]} / 律速 {r["R_min_limiting"]} m  κmax {r["k_max"]} 上限超え {r["over_kmax_m"]} m')
    for c in sorted(r['corners'], key=lambda c: -c['t_loss_s'])[:6]:
        print(f'    s {c["s"]:6.2f} ({c["x"]:5.2f},{c["y"]:5.2f}) R {c["R"]:.3f} v {c["v_apex"]:.2f} loss {c["t_loss_s"]:.3f} {c["zone"]}')


if __name__ == '__main__':
    main()
