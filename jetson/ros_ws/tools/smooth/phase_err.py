#!/usr/bin/env python3
"""実機の録画 (scan_truth の npz) で、加減速の場面ごとに速度の見積もりの誤差と位置のずれの伸びを比べる。
usage: phase_err.py <truth.npz...>
場面: 定速 (|a|<0.6)・加速 (a>0.6)・減速 (a<-0.6)・全開ブレーキ (thr<=-0.6)。a は本当の速度 v の 0.25 s 当てはめの微分。
誤差: ev = v_fus - v (融合の速度 - 本当)、位置のずれの伸び = 進行方向の誤差の時間微分 (m/s)。"""
import sys, numpy as np

def smooth_d(t, v, w=0.25):
    out = np.zeros_like(v)
    for i in range(len(t)):
        m = np.abs(t - t[i]) <= w / 2
        if m.sum() >= 3:
            out[i] = np.polyfit(t[m] - t[i], v[m], 1)[0]
    return out

rows = {k: [] for k in ('steady', 'accel', 'decel', 'fullbrake')}
tot = dict(n=0, sw=0, fb=0, T=0.0)
for f in sys.argv[1:]:
    d = np.load(f); t = d['t']; v = d['v']; thr = d['thr']
    mv = v > 0.3
    a = smooth_d(t, v)
    # 進行方向の位置の誤差
    ex = d['x_fus'] - d['x']; ey = d['y_fus'] - d['y']
    el = ex * np.cos(d['yaw']) + ey * np.sin(d['yaw'])
    del_ = smooth_d(t, el, 0.5)
    ev = d['v_fus'] - v
    good = mv & (d['inl'] > 0.6)
    ph = {'steady': np.abs(a) < 0.6, 'accel': a > 0.6, 'decel': (a < -0.6) & (thr > -0.6), 'fullbrake': thr <= -0.6}
    for k, m in ph.items():
        m = m & good
        rows[k].append((m.sum() * 0.025, ev[m], del_[m], a[m]))
    # スロットルの符号の切り替え (正 → 全開ブレーキ) の回数
    T = (t[mv][-1] - t[mv][0]) if mv.any() else 0
    s = np.sign(np.where(np.abs(thr) < 0.02, 0, thr))
    tot['sw'] += int(((s[:-1] > 0) & (thr[1:] <= -0.6) & mv[1:]).sum())
    tot['T'] += T
print(f'走行 {tot["T"]:.0f} s・正から全開ブレーキへの切り替え {tot["sw"]} 回 ({tot["sw"]/max(tot["T"],1)*60:.1f} 回/分)')
print(f'{"場面":<10}{"時間 s":>8}{"速度誤差 平均":>14}{"|速度誤差| 中央":>16}{"位置ずれの伸び 平均 m/s":>24}{"|a| 中央":>10}')
for k, L in rows.items():
    T = sum(x[0] for x in L); ev = np.concatenate([x[1] for x in L]); dl = np.concatenate([x[2] for x in L]); a = np.concatenate([x[3] for x in L])
    if len(ev) == 0: continue
    print(f'{k:<10}{T:8.1f}{ev.mean():14.3f}{np.median(np.abs(ev)):16.3f}{dl.mean():24.3f}{np.median(np.abs(a)):10.2f}')
