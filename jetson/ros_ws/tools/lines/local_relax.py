#!/usr/bin/env python3
"""route.yaml の線を、指定の箱の中だけ動かして曲率の上限 (左 kl・右 kr) に収める (10/14)。
壁 (図面 + fusion.yaml の match_extra_walls) から clear 以上・滑り板を避ける (min_curvature_qp.bounds)。
  python3 local_relax.py --base outer_u2 --box 7.3 0.4 10.4 2.9 [--box ...] --out route_x.yaml
目的: Σ(上限超えの曲率)² + w_len · 長さ + w_reg · Σ(Δα)²。L-BFGS-B。"""
import argparse, sys
import numpy as np, yaml
from scipy.optimize import minimize
sys.path.insert(0, '/home/jetson/ros_ws/tools')
import min_curvature_qp as q, speed_profile as sp, course  # noqa
import make_route as mr  # noqa

ROUTE = '/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'
FUS = '/home/jetson/ros_ws/src/minicar_fusion/config/fusion.yaml'


def find(o, key):
    if isinstance(o, dict):
        for k, v in o.items():
            if k == key:
                return v
            r = find(v, key)
            if r is not None:
                return r


EW = np.asarray(find(yaml.safe_load(open(FUS)), 'match_extra_walls'), float).reshape(-1, 4)


def kappa3(P, h):
    """h 点離れた 3 点の外接円の符号付き曲率 (閉ループ)。"""
    a, b, c = np.roll(P, h, 0), P, np.roll(P, -h, 0)
    ab, bc, ca = b - a, c - b, a - c
    cr = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    la, lb, lc = (np.hypot(*v.T) for v in (ab, bc, ca))
    return 2 * cr / np.maximum(la * lb * lc, 1e-9)


def lr_k(P):
    return kappa3(P, 3)


def segdist(p, w):
    a0, b0 = w[:2], w[2:]
    t = np.clip(np.dot(p - a0, b0 - a0) / np.dot(b0 - a0, b0 - a0), 0, 1)
    return float(np.hypot(*(p - a0 - t * (b0 - a0))))


def report(name, P, kl, kr):
    k = kappa3(P, 3)
    seg = np.hypot(*(np.roll(P, -1, 0) - P).T)
    W = np.vstack([np.asarray(course.WALLS_M, float), EW])
    dmin = np.array([min(segdist(p, w) for w in W) for p in P])
    bad = np.where((k > kl + 0.02) | (k < -kr - 0.02))[0]
    print(f'{name}: 全長 {seg.sum():.2f} m  左 max {k.max():.2f} 右 max {-k.min():.2f}  上限超え {len(bad)} 点'
          + (f' (最初 {P[bad[0]].round(2)})' if len(bad) else '') + f'  壁 min {dmin.min():.3f} m @ {P[dmin.argmin()].round(2)}')
    z = []
    for i in bad:
        if z and i - z[-1][-1] <= 3:
            z[-1].append(i)
        else:
            z.append([i])
    for g in z:
        print(f'    超え ({P[g[0]][0]:.2f},{P[g[0]][1]:.2f})〜({P[g[-1]][0]:.2f},{P[g[-1]][1]:.2f}) {len(g)} 点 max {np.abs(k[g]).max():.2f}')
    return k, dmin


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', default='outer_u2'); ap.add_argument('--out', required=True)
    ap.add_argument('--box', type=float, nargs=4, action='append', required=True)
    ap.add_argument('--kl', type=float, default=1 / 0.97); ap.add_argument('--kr', type=float, default=1 / 1.12)
    ap.add_argument('--clear', type=float, default=0.30); ap.add_argument('--wlen', type=float, default=0.3)
    ap.add_argument('--ds', type=float, default=0.10)
    a = ap.parse_args()
    d = yaml.safe_load(open(ROUTE))
    pts, s, L = sp.resample_closed(np.asarray(d[a.base]['waypoints'], float), a.ds)
    nrm = q.normals(pts)
    segs, clear = q.build_obstacles()
    segs = np.vstack([segs, EW]); clear = np.concatenate([clear, np.full(len(EW), a.clear)])
    clear = np.maximum(clear, a.clear)
    lo, hi = q.bounds(pts, nrm, segs, clear, 1.5)
    free = np.zeros(len(pts), bool)
    for x0, y0, x1, y1 in a.box:
        free |= (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
    # 箱の端はゆっくり動き出す (端の 5 点は固定)
    fi = np.where(free)[0]
    print(f'{a.base}: 自由な点 {len(fi)} / {len(pts)}')
    report('元', pts, a.kl, a.kr)
    lo_f, hi_f = np.minimum(lo[fi], 0), np.maximum(hi[fi], 0)

    def line(x):
        al = np.zeros(len(pts)); al[fi] = x
        return pts + al[:, None] * nrm, al

    def f(x):
        P, al = line(x)
        tot = 0.0
        for h in (2, 3, 5):
            k = kappa3(P, h)
            over = np.maximum(0, k - a.kl) + np.maximum(0, -k - a.kr)
            tot += 100.0 * np.sum(over ** 2)
        seg = np.hypot(*(np.roll(P, -1, 0) - P).T)
        dal = np.diff(np.concatenate([[0], al, [0]]))
        return tot + a.wlen * seg.sum() + 5.0 * np.sum(np.diff(dal) ** 2)

    x = np.clip(np.zeros(len(fi)), lo_f, hi_f)
    print(f'  目的 開始 {f(x):.3f}')
    for it in range(6):
        res = minimize(f, x, method='L-BFGS-B', bounds=list(zip(lo_f, hi_f)), options=dict(maxiter=5000, maxfun=500000, ftol=1e-12, gtol=1e-8))
        x = res.x
        Pq, _ = line(x); kq = lr_k(Pq)
        print(f'  反復 {it}: 目的 {res.fun:.4f}  {res.message}  0.3 m 弦の曲率 左 {kq.max():.2f} 右 {-kq.min():.2f}')
    P, al = line(x)
    P = np.asarray(mr.resample([tuple(p) for p in P], 0.10))
    k, dmin = report('結果', P, a.kl, a.kr)
    seg = np.hypot(*(np.diff(np.vstack([P, P[:1]]), axis=0)).T)
    yaml.safe_dump({'route': {'total_length_m': round(float(seg.sum()), 3),
                              'waypoints': [[round(float(u), 3), round(float(v), 3)] for u, v in P]}},
                   open(a.out, 'w'), default_flow_style=None, sort_keys=False)


if __name__ == '__main__':
    main()
