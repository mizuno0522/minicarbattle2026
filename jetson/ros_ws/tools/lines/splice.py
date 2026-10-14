#!/usr/bin/env python3
"""route.yaml の線の一部を幾何で作った区間に差し替える (10/14)。
  python3 splice.py --base outer_u2 --name outer_t --parts T [W ...] --write
--write で src の route.yaml に追記 (同名があれば置き換え)。部品:
  T  トンネルの折り返し: L1 を y 0.80 へ寄せ、中心 (8.25, 1.80) 半径 1.0 の半円で L2 の y 2.80 へ"""
import argparse, sys
import numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines'); sys.path.insert(0, '/home/jetson/ros_ws/tools')
import local_relax as lr, speed_profile as sp  # noqa

ROUTE = lr.ROUTE


def ease(x0, y0, x1, y1, n):
    """x0→x1 の間に y0→y1 を半余弦で (向きは x 軸に沿う)。"""
    t = np.linspace(0, 1, n)
    return np.c_[x0 + (x1 - x0) * t, y0 + (y1 - y0) * (1 - np.cos(np.pi * t)) / 2]


def part_T(P, ds):
    i0 = np.where((P[:, 1] < 1.6) & (np.abs(P[:, 0] - 6.6) < ds))[0][0]       # L1 の x 6.6
    i1 = np.where((P[:, 1] > 2.2) & (P[:, 1] < 3.0) & (np.abs(P[:, 0] - 7.0) < ds))[0][0]  # L2 の x 7.0
    yA, yB = P[i0, 1], P[i1, 1]
    cx, cy, R = 8.25, 1.80, 1.0
    a = ease(6.6, yA, cx, cy - R, 34)
    th = np.linspace(-np.pi / 2, np.pi / 2, 33)[1:-1]
    arc = np.c_[cx + R * np.cos(th), cy + R * np.sin(th)]
    b = ease(cx, cy + R, 7.0, yB, 26)
    return i0, i1, np.vstack([a, arc, b])


def line_pts(p0, p1, ds=0.05):
    n = max(2, int(np.hypot(*(np.subtract(p1, p0))) / ds) + 1)
    t = np.linspace(0, 1, n)[:, None]
    return np.asarray(p0) + t * (np.subtract(p1, p0))


def arc_pts(c, R, a0, a1, ds=0.05):
    n = max(3, int(abs(a1 - a0) * R / ds) + 1)
    th = np.linspace(a0, a1, n)
    return np.c_[c[0] + R * np.cos(th), c[1] + R * np.sin(th)]


WR = [1.0]


def part_W(P, ds):
    """西の外周: 北の直線 (y 5.72) → 半径 R の左の弧 → x 0.66 の直線 → 半径 R の左の弧 → 下の直線 (y 1.20)。"""
    R = WR[0]
    i0 = np.where((P[:, 1] > 5.5) & (np.abs(P[:, 0] - 2.6) < ds))[0][0]
    i1 = np.where((P[:, 1] < 1.6) & (np.abs(P[:, 0] - 2.4) < ds))[0][0]
    yN, xW, yS = 5.72, 0.66, 1.20
    pts = [ease(2.6, P[i0, 1], xW + R + 0.3, yN, 12)[:-1] if False else line_pts(P[i0], (xW + R, yN)),
           arc_pts((xW + R, yN - R), R, np.pi / 2, np.pi),
           line_pts((xW, yN - R), (xW, yS + R)),
           arc_pts((xW + R, yS + R), R, np.pi, 1.5 * np.pi),
           line_pts((xW + R, yS), P[i1])]
    seg = np.vstack([q[1:] if j else q for j, q in enumerate(pts)])
    return i0, i1, seg


PARTS = dict(T=part_T, W=part_W)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', default='outer_u2'); ap.add_argument('--name', required=True)
    ap.add_argument('--parts', nargs='+', required=True); ap.add_argument('--wr', type=float, default=1.0); ap.add_argument('--write', action='store_true')
    a = ap.parse_args()
    WR[0] = a.wr
    d = yaml.safe_load(open(ROUTE))
    P = np.asarray(d[a.base]['waypoints'], float)
    for nm in a.parts:
        P, _, _ = sp.resample_closed(P, 0.05)
        i0, i1, seg = PARTS[nm](P, 0.05)
        P = np.vstack([P[:i0], seg, P[i1 + 1:]]) if i0 < i1 else np.vstack([P[i1 + 1:i0], seg])
    P, _, _ = sp.resample_closed(P, 0.06)
    lr.report(a.name, P, 1 / 0.97, 1 / 1.12)
    k = lr.kappa3(P, 3)
    for i in np.where((k > 1 / 0.97) | (k < -1 / 1.12))[0]:
        pass
    seg = np.hypot(*(np.diff(np.vstack([P, P[:1]]), axis=0)).T)
    out = {'total_length_m': round(float(seg.sum()), 3), 'waypoints': [[round(float(x), 3), round(float(y), 3)] for x, y in P]}
    if a.write:
        txt = open(ROUTE).read()
        if f'\n{a.name}:' in txt:
            raise SystemExit(f'{a.name} は route.yaml に既にある (手で消してから)')
        with open(ROUTE, 'a') as f:
            f.write(f'# {a.name}: {a.base} に splice.py {" ".join(a.parts)} (2026-10-14、sim のみ・実機未走行)\n')
            yaml.safe_dump({a.name: out}, f, default_flow_style=None, sort_keys=False)
        print('route.yaml に追記')


if __name__ == '__main__':
    main()
