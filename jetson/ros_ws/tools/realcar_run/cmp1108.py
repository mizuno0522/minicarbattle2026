#!/usr/bin/env python3
"""scan_truth.py の出力 (LiDAR の真値) と融合の位置を、経路 outer_u2 の弧長で比べる (11/8 試走の解析)。
usage: cmp1108.py <truth.npz> [route]
区間 (弧長 1 m) ごとに: 前後のずれ (融合 − 真、+ は融合が先へ行っている)・横のずれ (+ は経路の左)・融合の速さ / 真の速さ。"""
import sys, math, yaml, numpy as np
Z = np.load(sys.argv[1]); route = sys.argv[2] if len(sys.argv) > 2 else 'outer_u2'
W = np.array(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))[route]['waypoints'], float)
seg = np.diff(W, axis=0); L = np.linalg.norm(seg, axis=1); S0 = np.r_[0, np.cumsum(L)]; TOT = S0[-1]
def proj(x, y):
    p = np.stack([x, y], 1)[:, None, :]; a = W[None, :-1]; d = seg[None]
    u = np.clip(((p - a) * d).sum(-1) / (L ** 2)[None], 0, 1); q = a + u[..., None] * d
    e = np.linalg.norm(p - q, axis=-1); i = e.argmin(1); k = np.arange(len(x))
    s = S0[i] + u[k, i] * L[i]; n = d[0, i]; lat = (n[:, 0] * (y - q[k, i, 1]) - n[:, 1] * (x - q[k, i, 0])) / L[i]
    return s, lat, e[k, i]
good = (Z['inl'] >= 0.55) & np.isfinite(Z['v'])
t = Z['t'][good]; st, lt, et = proj(Z['x'][good], Z['y'][good]); sf, lf, ef = proj(Z['x_fus'][good], Z['y_fus'][good])
ds = (sf - st + TOT / 2) % TOT - TOT / 2
v = Z['v'][good]; vf = Z['v_fus'][good]
mv = v > 0.5
# 走行ごとに分ける (3 s 以上空いたら別)
brk = np.r_[0, np.where(np.diff(t) > 3.0)[0] + 1, len(t)]
import time
print(f'経路 {route} 1 周 {TOT:.2f} m。真の位置が経路から 0.6 m 以内のスキャンだけ')
for a, b in zip(brk[:-1], brk[1:]):
    if b - a < 100: continue
    k = np.arange(a, b); k = k[(et[k] < 0.6)]
    if len(k) < 50: continue
    print(f'\n=== {time.strftime("%H:%M:%S", time.localtime(t[a]))}〜{time.strftime("%H:%M:%S", time.localtime(t[b-1]))}  真の速さ最大 {v[a:b].max():.2f}')
    print('  区間 s     n  前後ずれ中央  (5〜95%)     横ずれ融合-真  真の横   v融合/v真')
    for s0 in range(0, int(TOT) + 1, 2):
        m = k[(st[k] >= s0) & (st[k] < s0 + 2)]
        if len(m) < 5: continue
        mm = m[mv[m]]
        r = np.median(vf[mm] / v[mm]) if len(mm) > 5 else float('nan')
        print(f'  {s0:4.0f}-{s0+2:<4.0f} {len(m):4d}  {np.median(ds[m]):+6.2f}  ({np.percentile(ds[m],5):+5.2f}〜{np.percentile(ds[m],95):+5.2f})   {np.median(lf[m]-lt[m]):+6.2f}   {np.median(lt[m]):+6.2f}   {r:5.2f}')
