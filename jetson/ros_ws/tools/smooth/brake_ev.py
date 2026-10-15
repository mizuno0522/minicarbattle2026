#!/usr/bin/env python3
"""ブレーキの 1 回ごとに、本当の減速・融合の減速・位置のずれの増え方を見る。usage: brake_ev.py <truth.npz...>"""
import sys, numpy as np
R = []
for f in sys.argv[1:]:
    d = np.load(f); t = d['t']; v = d['v']; vf = d['v_fus']; thr = d['thr']
    ex = d['x_fus'] - d['x']; ey = d['y_fus'] - d['y']; el = ex * np.cos(d['yaw']) + ey * np.sin(d['yaw'])
    ent = np.where((thr[1:] < -0.3) & (thr[:-1] >= -0.3) & (v[1:] > 0.5))[0] + 1
    for i in ent:
        j = i
        while j < len(thr) - 1 and thr[j] < 0.0: j += 1
        if j - i < 4: continue
        dt = t[j] - t[i]
        R.append((dt, v[i], v[j], vf[i], vf[j], (v[i] - v[j]) / dt, (vf[i] - vf[j]) / dt, el[min(j + 8, len(el) - 1)] - el[max(i - 4, 0)], thr[i:j].min(), d['ax'][i:j].mean()))
R = np.array(R)
print(f'ブレーキ {len(R)} 回  長さ 中央 {np.median(R[:,0]):.2f} s')
print(f'本当の減速 中央 {np.median(R[:,5]):.2f} m/s² ({np.percentile(R[:,5],10):.2f}〜{np.percentile(R[:,5],90):.2f})   '
      f'融合の減速 中央 {np.median(R[:,6]):.2f} ({np.percentile(R[:,6],10):.2f}〜{np.percentile(R[:,6],90):.2f})   IMU ax 平均 中央 {np.median(R[:,9]):+.2f}')
print(f'ブレーキの後の速度: 本当 {np.median(R[:,2]):.2f}・融合 {np.median(R[:,4]):.2f} m/s (差 中央 {np.median(R[:,4]-R[:,2]):+.2f})')
print(f'1 回あたりの進行方向のずれの増え {np.median(R[:,7]):+.3f} m (平均 {R[:,7].mean():+.3f}、10〜90% {np.percentile(R[:,7],10):+.3f}〜{np.percentile(R[:,7],90):+.3f})')
# 速さ別
for lo, hi in ((0.5, 1.5), (1.5, 2.3), (2.3, 4)):
    m = (R[:, 1] >= lo) & (R[:, 1] < hi)
    if m.any(): print(f'  入りの速さ {lo}〜{hi}: {m.sum()} 回  本当の減速 {np.median(R[m,5]):.2f}  融合 {np.median(R[m,6]):.2f}  ずれの増え {np.median(R[m,7]):+.3f} m')
