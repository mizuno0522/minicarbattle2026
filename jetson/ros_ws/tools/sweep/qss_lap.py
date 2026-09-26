#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""準定常 (摩擦円 + 前後加速の上限 + 最高速) の最短周回時間。車両の要求仕様の見積り用。

  python3 tools/sweep/qss_lap.py [--route-yaml Y] vmax,ay,acc,brk ...
"""
import sys
import numpy as np
import yaml


def lap_time(P, vmax, ay, acc, brk):
    Pc = np.vstack([P, P[:1]])
    d = np.diff(Pc, axis=0)
    ds = np.hypot(*d.T)
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = np.abs(np.gradient(h)) / np.maximum(ds, 1e-6)
    k = np.convolve(np.r_[k[-3:], k, k[:3]], np.ones(7) / 7, 'valid')
    n = len(ds)
    v = np.minimum(vmax, np.sqrt(ay / np.maximum(k, 1e-6)))
    for _ in range(3):
        for i in range(2 * n):
            a, b = i % n, (i + 1) % n
            ax = acc * np.sqrt(max(0, 1 - (v[a] ** 2 * k[a] / ay) ** 2))
            v[b] = min(v[b], np.sqrt(v[a] ** 2 + 2 * ax * ds[a]))
        for i in range(2 * n, 0, -1):
            a, b = i % n, (i - 1) % n
            ax = brk * np.sqrt(max(0, 1 - (v[a] ** 2 * k[a] / ay) ** 2))
            v[b] = min(v[b], np.sqrt(v[a] ** 2 + 2 * ax * ds[b]))
    return float(np.sum(2 * ds / (v + np.roll(v, -1)))), float(ds.sum())


if __name__ == '__main__':
    args = sys.argv[1:]
    path = '/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'
    if args and args[0] == '--route-yaml':
        path, args = args[1], args[2:]
    P = np.array(yaml.safe_load(open(path))['shortcut']['waypoints'], float)
    for c in args:
        vmax, ay, acc, brk = map(float, c.split(','))
        t, L = lap_time(P, vmax, ay, acc, brk)
        print(f'{path.split("/")[-1]} L={L:.2f} vmax {vmax} ay {ay} acc {acc} brk {brk}: {t:.2f} s')
