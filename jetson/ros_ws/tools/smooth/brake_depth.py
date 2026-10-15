#!/usr/bin/env python3
"""ブレーキの深さ別に、本当の減速の揺れ・融合の速度誤差・位置のずれの増えを比べる。usage: brake_depth.py <truth.npz...>"""
import sys, numpy as np
R = []
for f in sys.argv[1:]:
    d = np.load(f); t = d['t']; v = d['v']; vf = d['v_fus']; thr = d['thr']
    ex = d['x_fus'] - d['x']; ey = d['y_fus'] - d['y']; el = ex * np.cos(d['yaw']) + ey * np.sin(d['yaw'])
    neg = (thr < -0.05) & (v > 0.5)
    i = 0
    while i < len(thr):
        if neg[i]:
            j = i
            while j < len(thr) and neg[j]: j += 1
            if j - i >= 4:
                dt = t[j - 1] - t[i]
                R.append((thr[i:j].min(), (v[i] - v[j - 1]) / dt, (vf[i] - vf[j - 1]) / dt,
                          vf[j - 1] - v[j - 1] - (vf[i] - v[i]), el[min(j + 8, len(el) - 1)] - el[max(i - 4, 0)], dt))
            i = j
        else: i += 1
R = np.array(R)
for lo, hi, nm in ((-0.45, -0.05, '浅い (〜-0.45)'), (-0.8, -0.45, '中 (-0.45〜-0.8)'), (-1.01, -0.8, '全開 (-0.8〜-1.0)')):
    m = (R[:, 0] > lo) & (R[:, 0] <= hi) if nm.startswith('浅') else (R[:, 0] > lo) & (R[:, 0] <= hi)
    m = (R[:, 0] <= hi) & (R[:, 0] > lo)
    if not m.any(): continue
    a = R[m]
    print(f'{nm:<16} {m.sum():3d} 回  長さ {np.median(a[:,5]):.2f} s  本当の減速 中央 {np.median(a[:,1]):.2f} (10〜90% {np.percentile(a[:,1],10):.2f}〜{np.percentile(a[:,1],90):.2f})  '
          f'融合 {np.median(a[:,2]):.2f}  速度誤差の増え {np.median(a[:,3]):+.2f} m/s  位置のずれの増え 中央 {np.median(a[:,4]):+.3f} m・平均 {a[:,4].mean():+.3f}')
