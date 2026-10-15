#!/usr/bin/env python3
"""トンネルの折り返し (壁の端 (8.35, 1.90) を回る左の 180 度) の半径を変えたときの見積もり (2026-10-15)。
下の車線 y 1.20 (東へ) → 外へふくらむ (y 1.90−R) → 中心 (CX, 1.90) 半径 R の半円 → 上の車線 y 2.60 (西へ)。
結果 (10/15): 半径を大きくすると長さが R に比例して伸び、速さは √R でしか上がらないので遅くなる (R 0.70 14.92 → 1.15 15.67 s/周)。"""
import sys, numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines2'); sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines')
import west as W, local_relax as lr, speed_profile as sp, splice as S  # noqa
def build(R, CX, base='outer_uw'):
    d = yaml.safe_load(open(W.ROUTE)); P = np.asarray(d[base]['waypoints'], float); P, _, _ = sp.resample_closed(P, 0.05)
    xa = CX - 1.3
    i0 = np.where((P[:, 1] > 2.2) & (P[:, 1] < 3.0) & (np.abs(P[:, 0] - xa) < 0.05))[0][0]
    i1 = np.where((P[:, 1] < 1.6) & (np.abs(P[:, 0] - xa) < 0.05))[0][0]
    cy = 1.90   # 走る向き: 下の車線 (y 1.20、東へ) → 左の 180 度 → 上の車線 (y 2.60、西へ)
    a = S.ease(xa, P[i1, 1], CX, cy - R, 26)
    th = np.linspace(-np.pi / 2, np.pi / 2, max(3, int(np.pi * R / 0.05)))[1:-1]
    arc = np.c_[CX + R * np.cos(th), cy + R * np.sin(th)]
    # ease は x を xa→CX の向きに作るので、上の車線へ戻る分は逆に並べる
    bb = S.ease(xa, P[i0, 1], CX, cy + R, 26)[::-1]
    seg = np.vstack([a, arc, bb])
    P = np.vstack([P[:i1], seg, P[i0 + 1:]]) if i1 < i0 else np.vstack([P[i0 + 1:i1], seg])
    P, _, _ = sp.resample_closed(P, 0.06)
    return P
print(f'{"半径・中心":<20}{"全長":>8}{"見積もり s/周":>14}')
for R, CX in ((0.70, 8.27), (0.85, 8.30), (1.0, 8.35), (1.15, 8.40), (1.15, 8.60)):
    try:
        P = build(R, CX); t, L = W.lap_est(P)
        print(f'R {R:.2f} 中心 x {CX:.2f}   {L:8.2f}{t:14.2f}')
    except Exception as e:
        print(R, CX, e)
