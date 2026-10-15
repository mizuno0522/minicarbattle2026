#!/usr/bin/env python3
"""ブレーキの入り方と加減速の往復を数える。usage: events.py <truth.npz...>"""
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.load(f); t = d['t']; v = d['v']; thr = d['thr']; mv = v > 0.3
    if not mv.any(): continue
    i0, i1 = np.where(mv)[0][[0, -1]]; sl = slice(i0, i1)
    T = t[i1] - t[i0]; th = thr[sl]; tt = t[sl]
    # ブレーキの入り: thr が -0.3 を下回った瞬間、その 0.3 s 前の最大値
    ent = np.where((th[1:] < -0.3) & (th[:-1] >= -0.3))[0] + 1
    pre = [th[max(0, i - 12):i].max() for i in ent]
    hard = sum(p > 0.05 for p in pre)
    dmin = [th[i:i + 20].min() for i in ent]
    # 加減速の往復: 0.5 s 平均のスロットルの増減が反転した回数
    k = 20; ths = np.convolve(th, np.ones(k) / k, 'same'); dd = np.sign(np.diff(ths[::10]))
    rev = int((dd[1:] * dd[:-1] < 0).sum())
    print(f'{f[-27:-4]}  走行 {T:5.1f} s  ブレーキ {len(ent):3d} 回 (正から 0.3 s 以内に入った {hard})  '
          f'ブレーキの深さ 中央 {np.median(dmin) if dmin else 0:+.2f}  全開(≤-0.9) {np.mean(th<=-0.9)*100:4.1f}%  '
          f'スロットル増減の反転 {rev/T*60:5.1f} 回/分  thr 上限 {th.max():.2f}')
