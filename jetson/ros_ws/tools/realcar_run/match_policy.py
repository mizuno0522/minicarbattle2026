#!/usr/bin/env python3
"""match_probe2.npy から、採否の決め方ごとの「採用の割合」と「採用したあとの誤差」を区間別に出す。"""
import numpy as np, os, sys
R = np.load(os.path.dirname(os.path.abspath(__file__)) + '/match_probe2.npy')
x, y, fit, inl, oa, ol, a0, l0, a1, l1, corr, dy1, dy0 = R.T
Z = [('L1', (y < 1.9) & (x >= 2.5) & (x < 8.0)), ('東 入口', (x >= 8.0) & (y < 1.9)), ('東 出口', (x >= 8.0) & (y >= 1.9) & (y < 3.2)), ('L2 前半', (y >= 1.9) & (y < 3.4) & (x >= 6.2) & (x < 8.0)), ('L2 後半', (y >= 1.9) & (y < 3.4) & (x >= 4.4) & (x < 6.2)),
     ('真ん中の U', (x < 4.4) & (x >= 1.75) & (y >= 1.9) & (y < 4.75)), ('L3', (y >= 3.4) & (y < 4.9) & (x >= 4.4) & (x < 8.4)), ('北東の角', (x >= 8.4) & (y >= 3.2)), ('北の直線', (y >= 4.9) & (x >= 1.5) & (x < 8.4)), ('西の外周', (x < 1.75) | ((x < 2.5) & (y < 1.9))), ('全体', x > -9)]
INL = float(os.environ.get('INL', 0.6)); OA = float(os.environ.get('OA', 0.002))
pol = {'いま (fit>=0.55)': ((fit >= 0.55) & (corr <= 0.6), None),
       '割合だけ': ((inl >= INL) & (corr <= 0.6), None),
       '割合 + 方向': ((inl >= INL) & (corr <= 0.6), oa >= OA)}
print(f'誤差は 進行方向 / 横方向 の |誤差| の 中央・90% 点 [m]。割合の下限 {INL}、進行方向が決まるとみなすコストの増え {OA}')
for nm, k in Z:
    if k.sum() < 8: continue
    print(f'{nm} ({k.sum()} 枚)  照合の前: 進行 {np.median(np.abs(a0[k])):.2f}/{np.percentile(np.abs(a0[k]), 90):.2f}  横 {np.median(np.abs(l0[k])):.2f}/{np.percentile(np.abs(l0[k]), 90):.2f}')
    for pn, (acc, full) in pol.items():
        fu = acc if full is None else acc & full; lat = acc & ~fu
        a = np.where(fu, a1, a0); l = np.where(acc, l1, l0)
        bad = (np.abs(a[k]) > np.abs(a0[k]) + 0.1) | (np.abs(l[k]) > np.abs(l0[k]) + 0.1)
        print(f'   {pn:16s} 採用 {100 * acc[k].mean():3.0f}% (うち横だけ {100 * lat[k].mean():3.0f}%)  後: 進行 {np.median(np.abs(a[k])):.2f}/{np.percentile(np.abs(a[k]), 90):.2f}  横 {np.median(np.abs(l[k])):.2f}/{np.percentile(np.abs(l[k]), 90):.2f}  照合で 0.1 m 以上悪くなった {100 * bad.mean():3.0f}%')
if '--obs' in sys.argv:
    g = (inl >= INL)
    for lo, hi in ((0, 0.0005), (0.0005, 0.001), (0.001, 0.002), (0.002, 0.004), (0.004, 0.008), (0.008, 1)):
        s = g & (oa >= lo) & (oa < hi)
        if s.sum() > 5: print(f'  進行方向のコストの増え {lo}-{hi}: {s.sum()} 枚、探索後の進行方向の誤差 中央 {np.median(np.abs(a1[s])):.2f} 90% {np.percentile(np.abs(a1[s]), 90):.2f} / 横 {np.median(np.abs(l1[s])):.2f} 90% {np.percentile(np.abs(l1[s]), 90):.2f}')
