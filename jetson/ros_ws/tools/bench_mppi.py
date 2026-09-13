#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
(K, N) 掃引で solve 時間を測る (M8: 測るまで採否を決めない)。

Jetson Orin Nano 実機で回し、go/no-go を判定する:
  合格線1: solve p95 < 20 ms (30 Hz = 33 ms に対する余裕)
  合格線2: 知覚・BT・cmd_arbiter の周期が落ちないこと (こちらは
           実走行スモークの `ros2 topic hz` で別途確認する)

  python3 tools/bench_mppi.py
  python3 tools/bench_mppi.py --solves 500 --json out.json
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from mppi_isolated import Track, SpeedProfile  # noqa: E402
import mppi_core  # noqa: E402

SWEEP = [(96, 15), (64, 15), (128, 15), (96, 20), (256, 33)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--solves', type=int, default=300)
    ap.add_argument('--json', default='')
    a = ap.parse_args()

    track = Track('shortcut')
    prof = SpeedProfile(track)
    # 代表シーン: 直線・中カーブ・ヘアピン・他車あり を巡回
    scenes = []
    for s in (2.0, 5.0, 8.5, 12.0, 16.0, 24.0):
        x0, y0 = track.point_at(s)
        x1, y1 = track.point_at(s + 0.1)
        yaw = math.atan2(y1 - y0, x1 - x0)
        scenes.append((track.body_reference(x0, y0, yaw, s),
                       track.body_sdf(x0, y0, yaw), s))
    rival = [dict(x=0.9, y=0.05, yaw=0.0, vx=0.3, vy=0.0)]

    results = {}
    print(f'=== bench_mppi ({a.solves} solves/構成, {len(scenes)} シーン巡回) ===')
    print('  K    N    p50 [ms]  p95 [ms]  最悪 [ms]  達成可能 Hz  判定')
    for K, N in SWEEP:
        params = dict(n_samples=K, n_steps=N)
        u_nom = None
        times = []
        for i in range(a.solves):
            ref, sdf, s = scenes[i % len(scenes)]
            rv = rival if i % 2 else None
            t0 = time.perf_counter()
            res = mppi_core.solve((0.0, 1.2), ref, sdf, params=params,
                                  u_nom=u_nom, rivals=rv,
                                  v_target=prof.horizon(s, N, 0.10), seed=i)
            times.append((time.perf_counter() - t0) * 1e3)
            u_nom = res.u_nom if res else None
        times = np.asarray(times[5:])          # ウォームアップを捨てる
        p50, p95, worst = (float(np.percentile(times, 50)),
                           float(np.percentile(times, 95)),
                           float(times.max()))
        hz = 1000.0 / p95
        ok = p95 < 20.0
        results[f'{K}x{N}'] = dict(p50_ms=round(p50, 2), p95_ms=round(p95, 2),
                                   worst_ms=round(worst, 2),
                                   hz_at_p95=round(hz, 1), go=ok)
        print(f'  {K:3d}  {N:3d}   {p50:7.2f}   {p95:7.2f}   {worst:8.2f}'
              f'   {hz:9.1f}   {"go" if ok else "NO-GO"}')

    k, n = 96, 15
    r = results[f'{k}x{n}']
    print(f'\n提案構成 (96×15): p95 = {r["p95_ms"]} ms → '
          + ('合格 (Q1: p95 < 20 ms)' if r['go'] else '不合格 → MPPI 不採用'))
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(results, f, ensure_ascii=False, indent=2)
        print(f'→ {a.json}')


if __name__ == '__main__':
    main()
