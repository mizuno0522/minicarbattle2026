#!/usr/bin/env python3
"""目標速度 (/arbiter/speed_target) とスロットル・本当の速度を並べ、揺れの元を探す。usage: target_vs_thr.py <bag> <truth.npz>"""
import sys, glob, sqlite3, numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
bag, npz = sys.argv[1], sys.argv[2]
c = sqlite3.connect(glob.glob(bag + '/*.db3')[0])
tid = {n: i for i, n in c.execute('select id,name from topics')}
def rd(name, T, f):
    r = [(ts * 1e-9, f(deserialize_message(b, T))) for ts, b in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid[name],))]
    return np.array(r)
tg = rd('/arbiter/speed_target', Float32, lambda m: m.data)
dc = rd('/drive_cmd', DriveCommand, lambda m: m.speed_mps)
d = np.load(npz); t = d['t']; mv = d['v'] > 0.3
i0, i1 = np.where(mv)[0][[0, -1]]; t0, t1 = t[i0], t[i1]
def seg(a): m = (a[:, 0] >= t0) & (a[:, 0] <= t1); return a[m]
tg, dc = seg(tg), seg(dc)
def rev_rate(tt, x, dt=0.25, thr=0.05):
    g = np.arange(tt[0], tt[-1], dt); y = np.interp(g, tt, x); dy = np.diff(y)
    s = np.sign(np.where(np.abs(dy) < thr, 0, dy)); s = s[s != 0]
    return (s[1:] * s[:-1] < 0).sum() / (tt[-1] - tt[0]) * 60
print(f'走行 {t1-t0:.1f} s')
print(f'MPPI の速度指令 (/drive_cmd)   増減の反転 {rev_rate(dc[:,0], dc[:,1]):5.1f} 回/分  (0.05 m/s 以上の変化)')
print(f'目標速度 (/arbiter/speed_target) 増減の反転 {rev_rate(tg[:,0], tg[:,1]):5.1f} 回/分')
print(f'本当の速度                       増減の反転 {rev_rate(t[i0:i1], d["v"][i0:i1]):5.1f} 回/分')
print(f'スロットル                       増減の反転 {rev_rate(t[i0:i1], d["thr"][i0:i1], thr=0.03):5.1f} 回/分')
# 目標と本当の速度の差
g = t[i0:i1]; vt = np.interp(g, tg[:, 0], tg[:, 1]); v = d['v'][i0:i1]; vf = d['v_fus'][i0:i1]
print(f'目標 - 本当: 平均 {np.mean(vt - v):+.2f}  |差| 中央 {np.median(np.abs(vt-v)):.2f} m/s   目標 - 融合: |差| 中央 {np.median(np.abs(vt-vf)):.2f}')
# 目標の変化の速さ (加速度として見た目標)
dg = np.gradient(np.interp(np.arange(t0, t1, 0.05), tg[:, 0], tg[:, 1]), 0.05)
print(f'目標の変化の速さ: 上げ 90% 点 {np.percentile(dg,90):.1f}・99% {np.percentile(dg,99):.1f}  下げ 10% 点 {np.percentile(dg,10):.1f}・1% {np.percentile(dg,1):.1f} m/s²')
np.savez('/home/jetson/ros_ws/scratchpad/smooth/tv_' + bag.rstrip('/').split('/')[-1] + '.npz', tg=tg, dc=dc)
