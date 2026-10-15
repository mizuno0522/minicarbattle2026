#!/usr/bin/env python3
"""近道 その 2 (2026-10-15): 車の舵で回れる半径だけで組む。sim の m05real と実機は舵 ±0.75 で最小半径 約 0.8 m
(ロッドの応急の上限)。route.yaml の shortcut や sc.py の線はトンネルの折り返しが R 0.37 で、車は回り切れずに
L2 の北側へ出て、右の U ターンが北へふくらむ (sim の軌跡で確認)。
形: L1 (y Y1) を東へ → 左の半円 (中心 (CXT, (Y1+Y2)/2)) → L2 (y Y2) を西へ → 右の半円 (中心 (CX, Y2+R)) で
②の開口を北へ (x GAPX で y 3.3 を横切る) → L3 を東へ (outer_w_hoio に接線でつなぐ)。
  python3 sc2.py                          候補の表
  python3 sc2.py --write NAME Y1 Y2 CXT R GAPX"""
import sys, argparse, numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines'); sys.path.insert(0, '/home/jetson/ros_ws/tools'); sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines2')
import local_relax as lr, speed_profile as sp  # noqa
from west import line_pts, arc_pts, lap_est, HALF
EW = [(7.25, 2.08, 8.20, 2.08), (7.35, 3.10, 8.25, 3.10), (7.10, 4.53, 8.15, 4.53), (3.50, 3.45, 4.15, 3.45)]
def build(Y1, Y2, CXT, R, GAPX, base='outer_w_hoio'):
    d = yaml.safe_load(open(lr.ROUTE)); P = np.asarray(d[base]['waypoints'], float); P, _, _ = sp.resample_closed(P, 0.05)
    RT = (Y2 - Y1) / 2; CY = Y2 + R
    CX = GAPX + np.sqrt(max(R * R - (3.3 - CY) ** 2, 0.0))
    i0 = np.where((P[:, 1] < 1.9) & (np.abs(P[:, 0] - (CXT - 1.2)) < 0.04))[0][0]          # L1 (東へ)
    # L3 へ出る所: 右の半円の頂点から東へ、hoio の L3 に接線でつなぐ
    i1 = np.where((P[:, 1] > 3.35) & (P[:, 1] < 4.65) & (np.abs(P[:, 0] - (CX + 1.0)) < 0.04))[0][-1]
    q1 = P[i1]
    best = None
    for ph in np.linspace(-np.pi, -2 * np.pi, 600):                                   # 右回り: 角度が減る
        c = np.array([CX + R * np.cos(ph), CY + R * np.sin(ph)]); tv = np.array([np.sin(ph), -np.cos(ph)])
        dv = q1 - c; dv /= np.linalg.norm(dv); e = 1 - tv @ dv
        if best is None or e < best[0]: best = (e, ph, c)
    _, pb, cb = best
    seg = [line_pts(P[i0], (CXT, Y1)), arc_pts((CXT, Y1 + RT), RT, -np.pi / 2, np.pi / 2),
           line_pts((CXT, Y2), (CX, Y2)), arc_pts((CX, CY), R, -np.pi / 2, pb), line_pts(cb, q1)]
    seg = np.vstack([q[1:] if j else q for j, q in enumerate(seg)])
    Q = np.vstack([P[:i0], seg, P[i1 + 1:]]); Q, _, _ = sp.resample_closed(Q, 0.06)
    return Q, CX
def clear(P, gap=(6.35, 7.35)):
    W = [w for w in lr.course.WALLS_M if not (abs(w[1] - 3.3) < 0.01 and abs(w[3] - 3.3) < 0.01 and min(w[0], w[2]) > 5.0)]
    W += [(gap[1], 3.3, 9.812, 3.3), (5.46, 3.3, gap[0], 3.3)] + EW
    W = np.asarray(W, float)
    m = (P[:, 0] > 5.5) & (P[:, 0] < 10.3) & (P[:, 1] > 0.5) & (P[:, 1] < 4.8)
    return min(min(lr.segdist(p, w) for w in W) for p in P[m]) - HALF
def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--write', nargs=6); a = ap.parse_args()
    if a.write:
        nm = a.write[0]; Y1, Y2, CXT, R, GAPX = map(float, a.write[1:]); P, CX = build(Y1, Y2, CXT, R, GAPX)
        if f'\n{nm}:' in open(lr.ROUTE).read(): raise SystemExit('既にある')
        seg = np.hypot(*(np.diff(np.vstack([P, P[:1]]), axis=0)).T)
        with open(lr.ROUTE, 'a') as f:
            f.write(f'# {nm}: 舵で回れる半径だけの近道 (sc2.py Y1 {Y1} Y2 {Y2} CXT {CXT} R {R} GAPX {GAPX}、開口 6.35〜7.35 前提、2026-10-15、sim のみ・実機未走行)\n')
            yaml.safe_dump({nm: {'total_length_m': round(float(seg.sum()), 3), 'waypoints': [[round(float(x), 3), round(float(y), 3)] for x, y in P]}}, f, default_flow_style=None, sort_keys=False)
        print('追記', nm, round(float(seg.sum()), 3)); return
    print(f'{"Y1":>5}{"Y2":>5}{"CXT":>6}{"R":>6}{"GAPX":>6}{"全長":>7}{"見積":>7}{"すき間":>7}{"右最小R":>8}{"左最小R":>8}')
    for Y1, Y2, CXT, R, GAPX in [(1.0, 2.6, 8.6, 0.8, 6.85), (1.0, 2.6, 8.7, 0.8, 6.85), (1.0, 2.6, 8.6, 0.85, 6.85), (1.05, 2.6, 8.6, 0.8, 6.85),
                                 (1.0, 2.55, 8.6, 0.8, 6.85), (1.0, 2.6, 8.6, 0.8, 6.8), (0.95, 2.6, 8.65, 0.8, 6.85)]:
        P, CX = build(Y1, Y2, CXT, R, GAPX); t, L = lap_est(P)
        P2, _, L2 = sp.resample_closed(P, 0.05); k = sp.curvature(P2, L2 / len(P2), 0.30)
        print(f'{Y1:5.2f}{Y2:5.2f}{CXT:6.2f}{R:6.2f}{GAPX:6.2f}{L:7.2f}{t:7.2f}{clear(P):7.3f}{1 / abs(k.min()):8.2f}{1 / k.max():8.2f}')
if __name__ == '__main__':
    main()
