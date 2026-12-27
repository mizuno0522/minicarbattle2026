#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
決勝並みの速さで走る相手車の「速さの配分」を作る (ROS 非依存)。

根拠 (2026-12-12 決勝の振り返り動画の結果表): 3 分間の周回数は 優勝 21 周・2 位 21 周、当日の最多 22 周、
1 回戦の勝者 16 周 → 1 周 8.6 s / 8.2 s / 11 s。コーナーで遅く直線で速い配分は、横・前後の加速度の上限から作り、
目標の 1 周の時間に合うように全体を合わせる。

    python3 race_pace.py --route ../../minicar_planning/config/route.yaml --lap 8.6 --laps 21 --out final_8.6s.csv
"""
import argparse
import csv
import math

import numpy as np

FINAL_LAP_S = 180.0 / 21.0          # 決勝の優勝車・2 位の平均 (3 分で 21 周)


def closed(pts, step=0.05):
    """閉じた折れ線を等間隔に取り直す。戻り値: 点 (N,2)、点の間隔 [m]、全長 [m]"""
    p = np.asarray(pts, float)
    if np.hypot(*(p[0] - p[-1])) > 1e-6:
        p = np.vstack([p, p[:1]])
    c = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    n = max(8, int(round(c[-1] / step)))
    s = np.linspace(0.0, c[-1], n, endpoint=False)
    return np.column_stack([np.interp(s, c, p[:, 0]), np.interp(s, c, p[:, 1])]), c[-1] / n, float(c[-1])


def curvature(p, ds, win=0.30):
    """曲率 [1/m]。win [m] の幅でならした進行方向の変化から求める (点の細かいがたつきを拾わない)。"""
    k = max(1, int(round(win / ds / 2)))
    d = np.roll(p, -k, axis=0) - np.roll(p, k, axis=0)
    a = np.arctan2(d[:, 1], d[:, 0])
    da = np.roll(a, -k) - np.roll(a, k)
    return np.abs((da + np.pi) % (2 * np.pi) - np.pi) / (2 * k * ds)


def profile(kap, ds, a_lat, a_acc, a_brk, v_max):
    """横加速度・加速・制動・最高速の上限を守る、周回の速さの配分 [m/s]"""
    v = np.minimum(v_max, np.sqrt(a_lat / np.maximum(kap, 1e-3)))
    n = len(v)
    for _ in range(2):
        for i in range(n):
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * a_acc * ds))
        for i in range(n - 1, -1, -1):
            v[i] = min(v[i], math.sqrt(v[(i + 1) % n] ** 2 + 2 * a_brk * ds))
    return v


def for_lap(pts, lap_s=FINAL_LAP_S, v_max=6.0):
    """
    目標の 1 周の時間になる配分を探す。
    戻り値: 点 (N,2)、間隔 [m]、速さ (N,) [m/s]、使った横加速度 [m/s^2]
    """
    p, ds, _ = closed(pts)
    kap = curvature(p, ds)
    lo, hi = 0.05, 60.0
    for _ in range(50):
        g = math.sqrt(lo * hi)
        v = profile(kap, ds, g, 0.6 * g, 0.9 * g, v_max)
        if float(np.sum(ds / v)) > lap_s:
            lo = g
        else:
            hi = g
    return p, ds, v, g


def _main():
    import yaml
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', required=True)
    ap.add_argument('--key', default='shortcut')
    ap.add_argument('--lap', type=float, default=FINAL_LAP_S)
    ap.add_argument('--laps', type=int, default=21)
    ap.add_argument('--start-x', type=float, default=3.99, help='スタートの車の中心の x [m] (規約の線 1/2/3 に前端をそろえると 2.19 / 3.99 / 5.79)')
    ap.add_argument('--offset', type=float, default=0.0, help='線を左へずらす [m]')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    r = yaml.safe_load(open(a.route))[a.key]['waypoints']
    p, ds, v, g = for_lap([q[:2] for q in r], a.lap)
    d = np.roll(p, -1, axis=0) - np.roll(p, 1, axis=0)
    yaw = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    p = p + a.offset * np.column_stack([-np.sin(yaw), np.cos(yaw)])
    low = np.where(p[:, 1] < 1.9)[0]                       # 下段 (スタートのあるレーン)
    i0 = int(low[np.argmin(np.abs(p[low, 0] - a.start_x))])
    rows, t, u = [], 0.0, 0.0
    rows += [(0.0, *p[i0], yaw[i0], 0.0), (1.0, *p[i0], yaw[i0], 0.0)]
    t = 1.0
    n = len(p)
    for k in range(a.laps * n):
        i = (i0 + k) % n
        u = min(v[i], math.sqrt(u * u + 2 * 0.6 * g * ds))   # スタートの加速
        t += ds / max(u, 0.15)
        j = (i + 1) % n
        if k % 2 == 1:
            rows.append((t, *p[j], yaw[j], u))
    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw', 'v'])
        for q in rows:
            w.writerow([f'{c:.3f}' for c in q])
    print(f'{a.out}: 1 周 {n * ds:.2f} m を {float(np.sum(ds / v)):.2f} s、平均 {n * ds / float(np.sum(ds / v)):.2f} m/s、'
          f'最低 {v.min():.2f}・最高 {v.max():.2f} m/s、横加速度 {g:.1f} m/s^2 ({g / 9.81:.2f} g)')


if __name__ == '__main__':
    _main()
