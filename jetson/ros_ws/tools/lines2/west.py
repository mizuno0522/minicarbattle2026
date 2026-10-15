#!/usr/bin/env python3
"""西の外周 (北の直線 → 左の 2 角 → 南の直線) の線の候補を作り、長さ・壁とでこぼこ道とのすき間・見積もりの周回時間を出す (2026-10-15)。
  python3 west.py                       候補の表だけ
  python3 west.py --write NAME R1 XW [R2]  route.yaml に outer_uw を土台にした線を追記 (sim のみ・実機未走行)
形: 北の直線 y=YN → 中心 (XW+R1, YN-R1) 半径 R1 の左の弧 → x=XW の直線 → 中心 (XW+R2, YS+R2) 半径 R2 の左の弧 → 南の直線 y=YS。
R1 + R2 = YN - YS のとき 1 本の大きな弧 (アウト・イン・アウト)。XW を でこぼこ道 (x 0.92〜1.71, y 2.61〜4.15) に寄せると短くなる。"""
import sys, argparse
import numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines'); sys.path.insert(0, '/home/jetson/ros_ws/tools')
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
import local_relax as lr, speed_profile as sp  # noqa
from course import GIMMICK_AREAS

ROUTE = lr.ROUTE
YN, YS = 5.72, 1.20
ROUGH = [g for g in GIMMICK_AREAS if g[0] == 'ROUGH'][0][1:]
HALF = 0.095


def line_pts(p0, p1, ds=0.05):
    n = max(2, int(np.hypot(*(np.subtract(p1, p0))) / ds) + 1)
    return np.asarray(p0) + np.linspace(0, 1, n)[:, None] * np.subtract(p1, p0)


def arc_pts(c, R, a0, a1, ds=0.05):
    th = np.linspace(a0, a1, max(3, int(abs(a1 - a0) * R / ds) + 1))
    return np.c_[c[0] + R * np.cos(th), c[1] + R * np.sin(th)]


def build(R1, XW, R2=None, base='outer_uw'):
    R2 = R1 if R2 is None else R2
    assert R1 + R2 <= YN - YS + 1e-6, '弧が重なる'
    d = yaml.safe_load(open(ROUTE)); P = np.asarray(d[base]['waypoints'], float)
    P, _, _ = sp.resample_closed(P, 0.05)
    xa = max(2.7, XW + R1 + 0.15); xb = max(2.5, XW + R2 + 0.15)
    i0 = np.where((P[:, 1] > 5.5) & (np.abs(P[:, 0] - xa) < 0.05))[0][0]
    i1 = np.where((P[:, 1] < 1.6) & (np.abs(P[:, 0] - xb) < 0.05))[0][0]
    pts = [line_pts(P[i0], (XW + R1, YN)), arc_pts((XW + R1, YN - R1), R1, np.pi / 2, np.pi)]
    if YN - R1 > YS + R2 + 1e-6:
        pts.append(line_pts((XW, YN - R1), (XW, YS + R2)))
    pts += [arc_pts((XW + R2, YS + R2), R2, np.pi, 1.5 * np.pi), line_pts((XW + R2, YS), P[i1])]
    seg = np.vstack([q[1:] if j else q for j, q in enumerate(pts)])
    P = np.vstack([P[:i0], seg, P[i1 + 1:]]) if i0 < i1 else np.vstack([P[i1 + 1:i0], seg])
    P, _, _ = sp.resample_closed(P, 0.06)
    return P


def rough_gap(P):
    x0, y0, x1, y1 = ROUGH
    dx = np.maximum(np.maximum(x0 - P[:, 0], P[:, 0] - x1), 0); dy = np.maximum(np.maximum(y0 - P[:, 1], P[:, 1] - y1), 0)
    return float((np.hypot(dx, dy)).min() - HALF)   # 車体の端からマットまで (負 = 乗る)


def lap_est(P, ay=4.5, a_acc=2.8, a_dec=2.0, vmax=3.0):
    P2, _, L = sp.resample_closed(P, 0.05); ds = L / len(P2)
    k = np.abs(sp.curvature(P2, ds, 0.30))
    vl = np.minimum(vmax, np.sqrt(ay / np.maximum(k, 1e-3)))
    v = sp.forward_backward(vl, ds, a_acc, a_dec)
    return sp.lap_time(v, ds), float(np.hypot(*(np.diff(np.vstack([P2, P2[:1]]), axis=0)).T).sum())


CANDS = [  # 名前, R1, XW, R2
    ('uw (今の最良 R1.4・x0.66)', 1.4, 0.66, None),
    ('寄せ x0.75 R1.4', 1.4, 0.75, None),
    ('寄せ x0.78 R1.4', 1.4, 0.78, None),
    ('寄せ x0.78 R1.2', 1.2, 0.78, None),
    ('寄せ x0.78 R1.6', 1.6, 0.78, None),
    ('OIO R2.0 x0.40', 2.0, 0.40, 2.0),
    ('OIO R2.26 x0.25 (1 本の弧)', 2.26, 0.25, 2.26),
    ('OIO R2.26 x0.50', 2.26, 0.50, 2.26),
    ('OIO R2.26 x0.78 (弧+寄せ)', 2.26, 0.78, 2.26),
    ('上 R1.8・下 R2.4 x0.50', 1.8, 0.50, 2.4),
    ('上 R2.0・下 R1.4 x0.66', 2.0, 0.66, 1.4),
]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--write', nargs='+')
    a = ap.parse_args()
    if a.write:
        nm, R1, XW = a.write[0], float(a.write[1]), float(a.write[2]); R2 = float(a.write[3]) if len(a.write) > 3 else None
        P = build(R1, XW, R2)
        lr.report(nm, P, 1 / 0.97, 1 / 1.12)
        txt = open(ROUTE).read()
        if f'\n{nm}:' in txt:
            raise SystemExit(f'{nm} は route.yaml に既にある')
        seg = np.hypot(*(np.diff(np.vstack([P, P[:1]]), axis=0)).T)
        out = {'total_length_m': round(float(seg.sum()), 3), 'waypoints': [[round(float(x), 3), round(float(y), 3)] for x, y in P]}
        with open(ROUTE, 'a') as f:
            f.write(f'# {nm}: outer_uw の西を west.py R1 {R1} XW {XW} R2 {R2 or R1} (2026-10-15、sim のみ・実機未走行)\n')
            yaml.safe_dump({nm: out}, f, default_flow_style=None, sort_keys=False)
        print('route.yaml に追記'); return
    print(f'{"候補":<28}{"全長 m":>8}{"見積もり s/周":>13}{"壁 min m":>10}{"マット m":>10}')
    for nm, R1, XW, R2 in CANDS:
        try:
            P = build(R1, XW, R2)
        except AssertionError as e:
            print(nm, e); continue
        W = np.vstack([np.asarray(lr.course.WALLS_M, float), lr.EW])
        west = P[(P[:, 0] < 3.2) & (P[:, 1] > 0.9) & (P[:, 1] < 6.0)]
        dmin = min(min(lr.segdist(p, w) for w in W) for p in west) - HALF
        t, L = lap_est(P)
        print(f'{nm:<28}{L:8.2f}{t:13.2f}{dmin:10.3f}{rough_gap(P):10.3f}')


if __name__ == '__main__':
    main()
