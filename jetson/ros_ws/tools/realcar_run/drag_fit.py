#!/usr/bin/env python3
"""舵を切っているときの余分な減速を録画から取り出す。usage: drag_fit.py <truth.npz ...>
加速度 (LiDAR から出した速度の 0.3 s 差分) − 車の式 (舵の抵抗なし) の残りを、v²κ² (横力の後ろ向き成分) と |κ| で並べる。"""
import sys, numpy as np
A = []
for f in sys.argv[1:]:
    d = np.load(f); t = d['t']
    if len(t) < 100: continue
    v = d['v']; cap = 0.42 if '161652' in f or '161350' in f else 0.38; thr = np.minimum(cap, d['thr'])
    res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys']); ok = np.isfinite(v) & (res < 0.08)
    n = len(t); h = 6                                     # 40 Hz の約 0.15 s ずつ前後
    i = np.arange(h, n - h); dt = t[i + h] - t[i - h]
    good = ok[i] & ok[i + h] & ok[i - h] & (dt > 0.2) & (dt < 0.45) & (v[i] > 0.6)
    for j in range(-h, h + 1): good &= ok[i + j]
    a = (v[i + h] - v[i - h]) / dt; vv = v[i]; kap = d['wz'][i] / np.maximum(0.3, vv); th = np.array([thr[k - h:k + h + 1].mean() for k in i])
    thmin = np.array([thr[k - h:k + h + 1].min() for k in i]); thmax = np.array([thr[k - h:k + h + 1].max() for k in i])
    coast = 0.6 + 0.2 * vv
    am = np.where(th > 0, np.maximum(-coast, np.minimum(2.8, (10.5 * (th - 0.075) - vv) / 0.83)), -(coast + 1.5 * -th))
    same = (thmin > 0) | (thmax <= 0)                     # 窓の中で駆動とブレーキが混ざらない
    g = good & same & (np.abs(a) < 8)
    A.append(np.column_stack([vv, kap, th, a - am])[g])
A = np.vstack(A); v, k, th, r = A.T; ak = np.abs(k); q = v ** 2 * k ** 2
print('点', len(A))
for nm, m in (('駆動', th > 0), ('惰行・ブレーキ', th <= 0)):
    print(nm)
    for lo, hi in ((0, 0.3), (0.3, 0.6), (0.6, 0.8), (0.8, 1.0), (1.0, 1.6)):
        for vlo, vhi in ((0.6, 1.2), (1.2, 1.8), (1.8, 2.4), (2.4, 3.6)):
            s = m & (ak >= lo) & (ak < hi) & (v >= vlo) & (v < vhi)
            if s.sum() >= 25: print(f'  |κ| {lo:.1f}-{hi:.1f} v {vlo:.1f}-{vhi:.1f}: 残り 中央 {np.median(r[s]):+.2f}  (n {s.sum()}, v²κ² 中央 {np.median(q[s]):.2f}, ay {np.median(v[s]**2*ak[s]):.1f})')
X = np.column_stack([q, np.maximum(0, ak - 0.7), np.ones(len(q))]); w = np.ones(len(r))
for _ in range(8):
    c = np.linalg.lstsq(X * w[:, None], r * w, rcond=None)[0]; e = r - X @ c; w = 1 / np.maximum(1, np.abs(e) / 0.5)
print('当てはめ 残り = %.3f × v²κ² + %.2f × max(0,|κ|−0.7) + %.2f' % tuple(c))
X = np.column_stack([q, np.ones(len(q))]); w[:] = 1
for _ in range(8):
    c = np.linalg.lstsq(X * w[:, None], r * w, rcond=None)[0]; e = r - X @ c; w = 1 / np.maximum(1, np.abs(e) / 0.5)
print('v²κ² だけ: %.3f × v²κ² + %.2f' % tuple(c))
