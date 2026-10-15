#!/usr/bin/env python3
"""近道 (②坂道) を、外周の線の「真ん中の U ターン」を坂の開口へ移した形で作る (2026-10-15)。
外周 (outer_w_hoio) の L2 を西へ → 中心 (CX, CY)・半径 R の右回りの半円で開口 (x 5.95〜7.05, y 3.3) を北へ抜ける → L3 を東へ、
残りは outer_w_hoio のまま。実機の舵は右の最小半径が約 1 m (10/12 実測) なので、route.yaml の shortcut (右 R 0.53) は回れない。
  python3 sc.py                   候補の表
  python3 sc.py --write NAME R CX  route.yaml に追記 (sim のみ・実機未走行)"""
import sys, argparse
import numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines'); sys.path.insert(0, '/home/jetson/ros_ws/tools')
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines2')
import local_relax as lr, speed_profile as sp  # noqa
from west import line_pts, arc_pts, lap_est, HALF
CY = 3.30
def build(R, CX, base='outer_w_hoio', lead=1.2):
    d = yaml.safe_load(open(lr.ROUTE)); P = np.asarray(d[base]['waypoints'], float)
    P, _, _ = sp.resample_closed(P, 0.05)
    xe = CX + lead
    i0 = np.where((P[:, 1] > 1.95) & (P[:, 1] < 3.25) & (np.abs(P[:, 0] - xe) < 0.04))[0][0]   # L2 (西へ)
    i1 = np.where((P[:, 1] > 3.35) & (P[:, 1] < 4.65) & (np.abs(P[:, 0] - xe) < 0.04))[0][-1]  # L3 (東へ)
    # 直線と円が接する点で入り・出る (折れを作らない)。右回り (角度が減る向き) の接線は (sin φ, -cos φ)
    def tang(q, phis, into):
        best = None
        for ph in phis:
            c = np.array([CX + R * np.cos(ph), CY + R * np.sin(ph)]); tv = np.array([np.sin(ph), -np.cos(ph)])
            dv = (c - q) if into else (q - c); dv = dv / np.linalg.norm(dv)
            e = 1 - tv @ dv
            if best is None or e < best[0]: best = (e, ph, c)
        return best[1], best[2]
    pa, ca = tang(P[i0], np.linspace(-np.pi / 6, -np.pi, 400), True)
    pb, cb = tang(P[i1], np.linspace(-np.pi, -11 * np.pi / 6, 400), False)
    seg = [line_pts(P[i0], ca), arc_pts((CX, CY), R, pa, pb), line_pts(cb, P[i1])]
    seg = np.vstack([q[1:] if j else q for j, q in enumerate(seg)])
    # L2 の i0 から L3 の i1 までの間 (真ん中の U ターン一式) を差し替える
    Q = np.vstack([P[:i0], seg, P[i1 + 1:]]) if i0 < i1 else np.vstack([P[i1 + 1:i0], seg])
    Q, _, _ = sp.resample_closed(Q, 0.06)
    return Q
def walls_min(P, box=(5.0, 1.9, 9.0, 4.8)):
    W = np.vstack([np.asarray(lr.course.WALLS_M, float), lr.EW[:3]])   # 開口の坂 (EW[3]) は壁にしない
    m = (P[:, 0] > box[0]) & (P[:, 0] < box[2]) & (P[:, 1] > box[1]) & (P[:, 1] < box[3])
    return min(min(lr.segdist(p, w) for w in W) for p in P[m]) - HALF
def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--write', nargs='+', help='NAME R CX [LEAD]')
    a = ap.parse_args()
    if a.write:
        nm, R, CX = a.write[0], float(a.write[1]), float(a.write[2]); lead = float(a.write[3]) if len(a.write) > 3 else 1.2; P = build(R, CX, lead=lead)
        txt = open(lr.ROUTE).read()
        if f'\n{nm}:' in txt: raise SystemExit(f'{nm} は既にある')
        seg = np.hypot(*(np.diff(np.vstack([P, P[:1]]), axis=0)).T)
        with open(lr.ROUTE, 'a') as f:
            f.write(f'# {nm}: outer_w_hoio の真ん中の U ターンを ②坂道の開口へ移した近道 (sc.py R {R} CX {CX} lead {lead}、2026-10-15、sim のみ・実機未走行)\n')
            yaml.safe_dump({nm: {'total_length_m': round(float(seg.sum()), 3), 'waypoints': [[round(float(x), 3), round(float(y), 3)] for x, y in P]}},
                           f, default_flow_style=None, sort_keys=False)
        print('追記', nm, round(float(seg.sum()), 3)); return
    print(f'{"R":>5}{"CX":>6}{"開口の x":>9}{"全長":>8}{"見積 s/周":>10}{"壁 min":>8}{"右の最小R":>10}')
    for R, CX in [(0.8, 7.30), (0.85, 7.35), (0.9, 7.40), (0.9, 7.30), (0.95, 7.40), (1.0, 7.45)]:
        P = build(R, CX); t, L = lap_est(P)
        P2, _, L2 = sp.resample_closed(P, 0.05); k = sp.curvature(P2, L2 / len(P2), 0.30)
        print(f'{R:5.2f}{CX:6.2f}{CX - R:9.2f}{L:8.2f}{t:10.2f}{walls_min(P):8.3f}{1 / abs(k.min()):10.2f}')
    for nm in ['shortcut', 'outer_w_hoio']:
        d = yaml.safe_load(open(lr.ROUTE)); P = np.asarray(d[nm]['waypoints'], float); t, L = lap_est(P)
        print(f'{nm:>11}{"":9}{L:8.2f}{t:10.2f}')
if __name__ == '__main__':
    main()
