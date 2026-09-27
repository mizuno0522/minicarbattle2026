#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""速度トレースを参照線の弧長へ射影し、区間ごとの実速度と準定常の上限を並べる。

  python3 tools/sweep/sub8_where.py trace.csv [--vmax 3 --ay 7.2 --acc 2.4 --brk 2.5]
"""
import argparse
import numpy as np
import yaml

ap = argparse.ArgumentParser()
ap.add_argument('csv', nargs='+')
ap.add_argument('--route', default='shortcut')
ap.add_argument('--vmax', type=float, default=3.0)
ap.add_argument('--ay', type=float, default=7.2)
ap.add_argument('--acc', type=float, default=2.4)
ap.add_argument('--brk', type=float, default=2.5)
ap.add_argument('--bin', type=float, default=1.0)
a = ap.parse_args()

R = yaml.safe_load(open(__import__("os").environ.get("ROUTE_YAML", "/home/jetson/ros_ws/src/minicar_planning/config/route.yaml")))
P = np.array(R[a.route]['waypoints'], float)
Pc = np.vstack([P, P[:1]])
d = np.diff(Pc, axis=0)
ds = np.hypot(*d.T)
S = np.r_[0, np.cumsum(ds)][:-1]
L = ds.sum()
h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
k = np.abs(np.gradient(h)) / np.maximum(ds, 1e-6)
k = np.convolve(np.r_[k[-3:], k, k[:3]], np.ones(7) / 7, 'valid')


def qss(vmax, ay, acc, brk):
    n = len(ds)
    v = np.minimum(vmax, np.sqrt(ay / np.maximum(k, 1e-6)))
    for _ in range(3):
        for i in range(2 * n):
            i0, i1 = i % n, (i + 1) % n
            ax = acc * np.sqrt(max(0, 1 - (v[i0] ** 2 * k[i0] / ay) ** 2))
            v[i1] = min(v[i1], np.sqrt(v[i0] ** 2 + 2 * ax * ds[i0]))
        for i in range(2 * n, 0, -1):
            i0, i1 = i % n, (i - 1) % n
            ax = brk * np.sqrt(max(0, 1 - (v[i0] ** 2 * k[i0] / ay) ** 2))
            v[i1] = min(v[i1], np.sqrt(v[i0] ** 2 + 2 * ax * ds[i1]))
    return v


vq = qss(a.vmax, a.ay, a.acc, a.brk)
tq = np.sum(2 * ds / (vq + np.roll(vq, -1)))
nb = int(np.ceil(L / a.bin))
tb_q = np.zeros(nb)
for i in range(len(ds)):
    tb_q[int(S[i] // a.bin)] += 2 * ds[i] / (vq[i] + vq[(i + 1) % len(ds)])

tb_all = []
for f in a.csv:
    D = np.genfromtxt(f, delimiter=',', names=True)
    t, x, y = D['sim_t'], D['x'], D['y']
    # 最後の sim_t リセット以降だけ使う
    j = np.where(np.diff(t) < -1)[0]
    if len(j):
        t, x, y = t[j[-1] + 1:], x[j[-1] + 1:], y[j[-1] + 1:]
    idx = np.array([np.argmin((P[:, 0] - xi) ** 2 + (P[:, 1] - yi) ** 2) for xi, yi in zip(x, y)])
    s = S[idx]
    # 周回をほどく
    ss = s.copy()
    off = 0
    for i in range(1, len(s)):
        if s[i] - s[i - 1] < -L / 2:
            off += L
        elif s[i] - s[i - 1] > L / 2:
            off -= L
        ss[i] = s[i] + off
    # 2 周目の頭〜最後の完全周の終わり (発進を除く)
    s0 = (np.floor(ss[0] / L) + 1) * L
    laps = int((ss[-1] - s0) // L)
    for lp in range(laps):
        a0, a1 = s0 + lp * L, s0 + (lp + 1) * L
        tb = np.zeros(nb)
        for b in range(nb):
            lo, hi = a0 + b * a.bin, min(a0 + (b + 1) * a.bin, a1)
            tb[b] = np.interp(hi, ss, t) - np.interp(lo, ss, t)
        tb_all.append(tb)
tb = np.median(np.array(tb_all), axis=0)
print(f'参照線 {a.route} {L:.2f} m / 準定常 {tq:.2f} s (vmax {a.vmax} ay {a.ay} acc {a.acc} brk {a.brk}) / 実測 {tb.sum():.2f} s (周 {len(tb_all)})')
print(' s[m]      x     y    κmax  実測s  上限s   損失s  実v   上限v')
for b in np.argsort(-(tb - tb_q))[:12]:
    m = (S >= b * a.bin) & (S < (b + 1) * a.bin)
    i = np.where(m)[0][0]
    print(f'{b*a.bin:5.1f} {P[i,0]:6.2f} {P[i,1]:5.2f} {k[m].max():5.2f} {tb[b]:6.2f} {tb_q[b]:6.2f} {tb[b]-tb_q[b]:+6.2f} {a.bin/tb[b]:5.2f} {a.bin/tb_q[b]:5.2f}')
