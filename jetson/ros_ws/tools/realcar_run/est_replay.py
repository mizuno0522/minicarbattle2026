#!/usr/bin/env python3
"""スロットルと舵の指令だけから速度を見積もる式を録画でなぞり、LiDAR から出した本当の速度と比べる。
usage: est_replay.py <truth.npz ...>
  old: いまのブリッジ (一次遅れ 0.3 s、惰行 0.6、ブレーキ 0.6 + 3.5|thr|)
  new: 実測から取り出した車の式 (時定数 0.83 s・加速の上限 2.8・惰行 0.6 + 0.2 v・ブレーキ 1.5|thr|・大きく切ったときの抵抗)"""
import sys, math, numpy as np
SC = np.array([-0.75, -0.65, -0.55, -0.45, -0.35, -0.25, -0.15, -0.05, 0.05, 0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75])
SK = np.array([-1.18, -1.11, -1.05, -0.97, -0.77, -0.58, -0.37, -0.18, -0.02, 0.13, 0.34, 0.55, 0.76, 0.88, 0.99, 1.27])
def old(thr, st, t, cap=0.38, G=10.0, off=0.075, vmax=3.05):
    v = 0.0; out = []
    for i in range(len(t)):
        dt = min(0.2, t[i] - t[i - 1]) if i else 0.0; th = min(cap, thr[i])
        vt = max(0.0, min(vmax, G * (th - off))) if th > 0 else -max(0.0, min(0.6, 1.5 * (-th - 0.08)))
        vn = v + min(1.0, dt / 0.3) * (vt - v)
        if v > 0 and vn < v: vn = max(vn, v - (0.6 if th >= 0 else min(4.5, 0.6 + 3.5 * -th)) * dt)
        v = vn; out.append(v)
    return np.array(out)
def new(thr, st, t, cap=0.38, G=10.5, off=0.075, tau=0.83, amax=2.8, c0=0.6, c1=0.2, bg=1.5, dg=1.0, k0=0.7, sdel=0.14):
    v = 0.0; out = []; std = np.interp(t - sdel, t, st)
    for i in range(len(t)):
        dt = min(0.2, t[i] - t[i - 1]) if i else 0.0; th = min(cap, thr[i])
        kap = abs(float(np.interp(max(-0.75, min(0.75, std[i])), SC, SK))); drag = dg * max(0.0, kap - k0); coast = c0 + c1 * abs(v)
        if th > 0.0:
            a = min(amax, (G * (th - off) - v) / tau)
            a = 0.0 if (v < 0.03 and a <= drag) else (max(a, -coast) if v > 0 else a) - (drag if (v > 0 or a > drag) else 0.0)
        elif v > 0.05: a = -(coast + drag + bg * -th)
        else: a = -v / 0.3
        v = max(0.0, v + a * dt); out.append(v)
    return np.array(out)
if __name__ == '__main__':
    print('録画     見積もり   速度の誤差 RMS  偏り   | 3 周の距離 (本当 → 見積もり) | 東の折り返しの中の距離の過大 (通過の中央)')
    for f in sys.argv[1:]:
        d = np.load(f); t = d['t']; v = d['v']; cap = 0.42 if '161652' in f or '161350' in f else 0.38
        res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys']); ok = np.isfinite(v) & (res < 0.08); dt = np.diff(t, prepend=t[0]); dt[dt > 0.2] = 0
        x, y = d['xs'], d['ys']; idx = np.where((x >= 8.0) & (y < 3.2))[0]; G = [g for g in np.split(idx, np.where(np.diff(idx) > 8)[0] + 1) if len(g) > 25]
        for nm, est in (('融合 (参考)', d['v_fus']), ('old', old(d['thr'], d['steer'], t, cap)), ('new', new(d['thr'], d['steer'], t, cap))):
            e = (est - v)[ok & (v > 0.3)]; hp = np.median([np.sum((est[g] - np.nan_to_num(v[g])) * dt[g]) for g in G]) if G else float('nan')
            print(f'{f.split("_")[-2]}  {nm:10s}  {np.sqrt(np.mean(e ** 2)):.2f}          {np.mean(e):+.2f}  | {np.nansum(np.where(np.isfinite(v), v, 0) * dt):6.1f} → {np.sum(est * dt):6.1f} m           | {hp:+.2f} m')
