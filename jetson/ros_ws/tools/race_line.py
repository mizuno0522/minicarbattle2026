#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""参照線 (route.yaml の shortcut) を、壁余裕を守ったまま曲率最小の線へ動かす (sim 検証用の候補を作る)。

各点を左法線方向に n だけずらし、閉ループの二階差分 (≒曲率) の二乗和 + reg·n² を
有界線形最小二乗 (scipy lsq_linear) で最小化する。
  - n の範囲: 壁までの法線距離 − margin の内側、かつ ±band
  - 保護箱 (--keep x0 y0 x1 y1、既定は④の一帯) の中は動かさない (滑り板避けと④の壁余裕を守る)
  - 解いたあと、真の最近壁距離 (線分距離) が margin を割る点・車体幅ぶんが滑り板にかかる点は
    範囲を締めて解き直す
  python3 tools/race_line.py --out scratchpad/sub8/route_rl.yaml [--margin 0.30 --band 0.6 --reg 1e-3]
"""
import argparse
import os
import sys

import numpy as np
import yaml
from scipy.optimize import lsq_linear
from scipy.sparse import diags, csr_matrix, vstack

WS = '/home/jetson/ros_ws'
sys.path.insert(0, f'{WS}/tools')
sys.path.insert(0, f'{WS}/src/minicar_sim/scripts')
import corridor_width_profile as cw     # noqa: E402
import course                           # noqa: E402

ROUTE = f'{WS}/src/minicar_planning/config/route.yaml'


def seg_dist(walls, p, with_point=False):
    a = walls[:, :2]
    e = walls[:, 2:] - a
    t = np.clip(((p - a) * e).sum(1) / np.maximum((e * e).sum(1), 1e-12), 0, 1)
    q = a + e * t[:, None]
    d = np.hypot(*(p - q).T)
    k = int(np.argmin(d))
    return (float(d[k]), q[k]) if with_point else float(d[k])


def resample(P, step):
    Pc = np.vstack([P, P[:1]])
    ds = np.hypot(*np.diff(Pc, axis=0).T)
    s = np.r_[0, np.cumsum(ds)]
    n = int(round(s[-1] / step))
    u = np.linspace(0, s[-1], n, endpoint=False)
    return np.stack([np.interp(u, s, Pc[:, 0]), np.interp(u, s, Pc[:, 1])], 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', default='shortcut')
    ap.add_argument('--margin', type=float, default=0.30)
    ap.add_argument('--band', type=float, default=0.6)
    ap.add_argument('--reg', type=float, default=1e-3)
    ap.add_argument('--keep', type=float, nargs=4, action='append',
                    help='動かさない箱 x0 y0 x1 y1 (複数可)。既定: ④の一帯 8.0 3.4 10.4 6.2')
    ap.add_argument('--step', type=float, default=0.06)
    ap.add_argument('--src', default=ROUTE, help='元の参照線 (sim 掃引が route.yaml を差し替え中はバックアップを渡す)')
    ap.add_argument('--method', choices=['lsq', 'nl'], default='nl',
                    help='lsq: 二階差分の有界最小二乗 (点の番号が固定なので大回りを嫌う) / '
                         'nl: 弧長あたりの曲率 ∫κ²ds + w_len·L を L-BFGS-B で直接最小化')
    ap.add_argument('--w-len', type=float, default=0.0, help='nl の周長の重み')
    ap.add_argument('--ctrl-m', type=float, default=0.30, help='nl の制御点の間隔 [m]')
    ap.add_argument('--maxiter', type=int, default=300)
    ap.add_argument('--w-wall', type=float, default=2000.0, help='壁余裕の罰則の重み')
    ap.add_argument('--kcap', type=float, default=2.13, help='曲率の上限 (車の最小旋回 = L/tan(δmax))')
    ap.add_argument('--w-kcap', type=float, default=0.0, help='曲率が kcap を超えたぶんの罰則の重み (0 で無効)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    keeps = a.keep or [[8.0, 3.4, 10.4, 6.2]]

    cw.ROUTE_YAML = a.src
    P = resample(cw.load_route(a.route), a.step)
    N = len(P)
    _, L, _, nrm = cw.geometry(P)
    walls = np.asarray(course.WALLS_M, float)
    dl = np.array([cw.ray_dist(walls, p, +v) for p, v in zip(P, nrm)])
    dr = np.array([cw.ray_dist(walls, p, -v) for p, v in zip(P, nrm)])
    # 壁余裕の目標は地点ごと: margin か、その地点の通路幅の半分 − 2 cm の小さいほう (⑤の 0.70 m レーンなど)
    marg = np.minimum(a.margin, 0.5 * (dl + dr) - 0.02)
    # 範囲は band と「壁を越えない」だけ。壁余裕は目的関数の罰則 (w_wall) で守る
    hi = np.minimum(dl - 0.12, a.band)
    lo = np.maximum(-(dr - 0.12), -a.band)
    fixed = np.array([any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in keeps) for x, y in P])
    # 保護箱の縁で急に動かないよう、箱の前後 0.5 m は範囲を線形に絞る
    ramp = int(0.5 / a.step)
    lim = np.full(N, np.inf)
    for i in np.where(fixed)[0]:
        for j in range(-ramp, ramp + 1):
            lim[(i + j) % N] = min(lim[(i + j) % N], abs(j) * a.band / ramp)
    hi, lo = np.minimum(hi, lim), np.maximum(lo, -lim)
    hi, lo = np.maximum(hi, 0.0), np.minimum(lo, 0.0)     # 最初は元の線 (n=0) を可にしておき、検査で締める

    # 二階差分 (閉ループ)
    I = np.arange(N)
    D2 = csr_matrix((np.r_[np.ones(N), -2 * np.ones(N), np.ones(N)],
                     (np.r_[I, I, I], np.r_[(I - 1) % N, I, (I + 1) % N])), shape=(N, N))
    D2 = D2 / a.step ** 2          # 二階差分を曲率の単位 (1/m) に揃える (reg の効きが刻みに依らないように)
    A = vstack([D2 @ diags(nrm[:, 0]), D2 @ diags(nrm[:, 1]), np.sqrt(a.reg) * diags(np.ones(N))]).tocsr()
    b = -np.r_[D2 @ P[:, 0], D2 @ P[:, 1], np.zeros(N)]
    def kappa_cost(n):
        Q = P + nrm * n[:, None]
        a_, b_, c_ = np.roll(Q, 1, 0), Q, np.roll(Q, -1, 0)
        ab = np.hypot(*(b_ - a_).T)
        bc = np.hypot(*(c_ - b_).T)
        ca = np.hypot(*(a_ - c_).T)
        cross = (b_ - a_)[:, 0] * (c_ - b_)[:, 1] - (b_ - a_)[:, 1] * (c_ - b_)[:, 0]
        k = 2.0 * cross / np.maximum(ab * bc * ca, 1e-12)        # Menger 曲率
        ds = 0.5 * (ab + bc)
        over = np.maximum(0.0, np.abs(k) - a.kcap)
        return float(np.sum(k * k * ds) + a.w_len * np.sum(bc) + a.w_kcap * np.sum(over * over * ds))

    def solve_nl(lo_s, hi_s, n0):
        from scipy.optimize import minimize
        eps = 1e-6

        # 局所の寄与を正しく出すため、各点の近傍 (i-1..i+1) の曲率だけで勾配を取る
        def wall_pen(Q):
            """罰則 Σ w (margin − d)² と各点の勾配 (横ずれ方向)。d は真の最近壁距離。"""
            A0 = walls[:, :2]
            E = walls[:, 2:] - A0
            t = np.clip(((Q[:, None, :] - A0[None]) * E[None]).sum(2) / np.maximum((E * E).sum(1), 1e-12)[None], 0, 1)
            C = A0[None] + E[None] * t[..., None]
            D = np.hypot(Q[:, None, 0] - C[..., 0], Q[:, None, 1] - C[..., 1])
            k = np.argmin(D, axis=1)
            d = D[np.arange(N), k]
            wq = C[np.arange(N), k]
            viol = np.maximum(0.0, marg - d) * (~fixed)
            f = a.w_wall * float(np.sum(viol ** 2))
            dd_dn = ((Q - wq) / np.maximum(d, 1e-9)[:, None] * nrm).sum(1)
            g = -2.0 * a.w_wall * viol * dd_dn
            return f, g

        def fg_local(n):
            Q = P + nrm * n[:, None]
            fw, gw = wall_pen(Q)
            f0 = kappa_cost(n) + fw
            g = np.empty(N)
            base = _terms(Q)
            for i in range(N):
                Qi = Q.copy()
                Qi[i] += nrm[i] * eps
                idx = [(i - 2) % N, (i - 1) % N, i, (i + 1) % N, (i + 2) % N]
                g[i] = (sum(_term(Qi, j) for j in idx) - sum(base[j] for j in idx)) / eps
            return f0, g + gw

        # 6 cm 刻みの点を直接動かすと悪条件で進まないので、ctrl_m おきの制御点を
        # 周期 3 次スプラインでつないだ横ずれ n = B c を変数にする
        from scipy.interpolate import CubicSpline
        S = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        Ltot = S[-1] + np.hypot(*(P[0] - P[-1]))
        M = max(8, int(round(Ltot / a.ctrl_m)))
        u = np.linspace(0, Ltot, M, endpoint=False)
        B = np.zeros((N, M))
        for m in range(M):
            e = np.zeros(M + 1)
            e[m] = 1.0
            if m == 0:
                e[M] = 1.0
            B[:, m] = CubicSpline(np.r_[u, Ltot], e, bc_type='periodic')(S)
        # 制御点の範囲: その制御点が効く区間 (±ctrl_m) の最も狭い範囲
        clo, chi = np.empty(M), np.empty(M)
        for m in range(M):
            w = np.abs(S - u[m])
            w = np.minimum(w, Ltot - w) <= a.ctrl_m
            clo[m], chi[m] = lo_s[w].max(), hi_s[w].min()
        bad_c = clo > chi                   # 近くの点が逆向きに押し合う所は中間に固定
        clo[bad_c] = chi[bad_c] = 0.5 * (clo[bad_c] + chi[bad_c])
        chi = np.maximum(chi, clo + 1e-9)
        c0 = np.linalg.lstsq(B, n0, rcond=None)[0]
        c0 = np.clip(c0, clo, chi)

        def fgc(c):
            f0, g = fg_local(B @ c)
            return f0, B.T @ g

        res = minimize(fgc, c0, jac=True, method='L-BFGS-B',
                       bounds=list(zip(clo, chi)), options=dict(maxiter=a.maxiter))
        print(f'  L-BFGS-B: {res.message} it {res.nit} cost {kappa_cost(B @ c0):.1f} → {res.fun:.1f} (制御点 {M})')
        return B @ res.x

    def _term(Q, j):
        a_, b_, c_ = Q[(j - 1) % N], Q[j], Q[(j + 1) % N]
        ab, bc, ca = np.hypot(*(b_ - a_)), np.hypot(*(c_ - b_)), np.hypot(*(a_ - c_))
        cross = (b_ - a_)[0] * (c_ - b_)[1] - (b_ - a_)[1] * (c_ - b_)[0]
        k = 2.0 * cross / max(ab * bc * ca, 1e-12)
        over = max(0.0, abs(k) - a.kcap)
        return (k * k + a.w_kcap * over * over) * 0.5 * (ab + bc) + a.w_len * bc

    def _terms(Q):
        return [_term(Q, j) for j in range(N)]

    n = np.zeros(N)
    for it in range(8):
        lo_s = np.minimum(lo, hi - 1e-9)
        if a.method == 'lsq':
            n = lsq_linear(A, b, bounds=(lo_s, hi), lsmr_tol='auto', max_iter=5000).x
        else:
            n = solve_nl(lo_s, hi, np.clip(n, lo_s, hi))
        Q = P + nrm * n[:, None]
        bad = 0
        nwall = 0
        for i, q in enumerate(Q):
            if fixed[i]:
                continue                     # 保護箱の中は元の線 (手で詰めた余裕) のまま
            d, wq = seg_dist(walls, q, with_point=True)
            side = [q + nrm[i] * 0.095, q - nrm[i] * 0.095]
            onlow = any(course.surface_at(*p) == 'MU_LOW' for p in side + [q])
            if d < marg[i] - 0.02:
                nwall += 1
            if onlow:
                bad += 1
                hi[i] = min(hi[i], max(0.0, n[i] - 0.03)) if n[i] > 0 else hi[i]
                lo[i] = max(lo[i], min(0.0, n[i] + 0.03)) if n[i] < 0 else lo[i]
        print(f'反復 {it}: 滑り板 {bad} 点 / 壁余裕 {a.margin} を 2 cm 以上割る点 {nwall}')
        if bad == 0:
            break
    Q = resample(Q, a.step)
    clr = np.array([seg_dist(walls, q) for q in Q])
    Lq = np.hypot(*np.diff(np.vstack([Q, Q[:1]]), axis=0).T).sum()
    print(f'点 {len(Q)}  1周 {L:.2f} → {Lq:.2f} m  壁余裕 min {clr.min():.3f} m  |n| max {np.abs(n).max():.2f} m')
    d = yaml.safe_load(open(a.src))
    d[a.route]['waypoints'] = [[round(float(x), 3), round(float(y), 3)] for x, y in Q]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, 'w') as f:
        f.write(f'# tools/race_line.py が生成 (margin {a.margin} band {a.band} reg {a.reg} keep {keeps})。sim 検証用。\n')
        yaml.safe_dump(d, f, default_flow_style=None, sort_keys=False, allow_unicode=True)


if __name__ == '__main__':
    main()
