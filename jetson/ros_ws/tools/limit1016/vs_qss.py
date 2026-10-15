#!/usr/bin/env python3
"""sim の録画の本当の速度を、参照線の準定常の速度と弧長ごとに比べる。usage: vs_qss.py <route> vmax,ay,acc,brk <bag...>"""
import sys, glob, sqlite3, yaml, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/tools/sweep')
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
route, prm = sys.argv[1], list(map(float, sys.argv[2].split(',')))
P = np.array(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))[route]['waypoints'], float)
# 準定常の速度 (qss_lap と同じ式)
vmax, ay, acc, brk = prm
Pc = np.vstack([P, P[:1]]); d = np.diff(Pc, axis=0); ds = np.hypot(*d.T); h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
k = np.abs(np.gradient(h)) / np.maximum(ds, 1e-6); k = np.convolve(np.r_[k[-3:], k, k[:3]], np.ones(7) / 7, 'valid'); n = len(ds)
v = np.minimum(vmax, np.sqrt(ay / np.maximum(k, 1e-6)))
for _ in range(3):
    for i in range(2 * n):
        a, b = i % n, (i + 1) % n; v[b] = min(v[b], np.sqrt(v[a] ** 2 + 2 * acc * np.sqrt(max(0, 1 - (v[a] ** 2 * k[a] / ay) ** 2)) * ds[a]))
    for i in range(2 * n, 0, -1):
        a, b = i % n, (i - 1) % n; v[b] = min(v[b], np.sqrt(v[a] ** 2 + 2 * brk * np.sqrt(max(0, 1 - (v[a] ** 2 * k[a] / ay) ** 2)) * ds[b]))
s = np.r_[0, np.cumsum(ds)][:-1]; L = ds.sum()
SEG = 12; edges = np.linspace(0, L, SEG + 1)
tq = np.array([np.sum((2 * ds / (v + np.roll(v, -1)))[(s >= edges[j]) & (s < edges[j + 1])]) for j in range(SEG)])
for src in sys.argv[3:]:
    db = sqlite3.connect(glob.glob(src.rstrip('/') + '/*.db3')[0]); tp = {nm: i for i, nm in db.execute('select id,name from topics')}
    o = np.array([(ts / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.angular.z) for ts, m in
                  ((ts, deserialize_message(dd, Odometry)) for ts, dd in db.execute('select timestamp,data from messages where topic_id=?', (tp['/sim/odom_truth'],)))])
    # 弧長に射影 (最近点)、2 周目以降の 1 周だけ
    idx = np.array([np.argmin(np.hypot(P[:, 0] - x, P[:, 1] - y)) for x, y in o[:, 1:3]]); so = s[idx]
    lap = np.r_[0, np.cumsum((np.diff(so) < -L / 2).astype(int))]
    m = lap == 2
    if m.sum() < 50: m = lap == 1
    t, sl, vv, wz = o[m, 0], so[m], o[m, 3], o[m, 4]
    seg = np.minimum((sl / L * SEG).astype(int), SEG - 1); dt = np.r_[np.diff(t), 0]
    ts = np.array([dt[seg == j].sum() for j in range(SEG)])
    print(f'{src}: 1 周 {ts.sum():.2f} s (準定常 {tq.sum():.2f})  横加速度 99% 点 {np.percentile(np.abs(vv * wz), 99):.2f}  最高速 {vv.max():.2f}')
    for j in range(SEG):
        mm = seg == j; p0 = P[np.argmin(np.abs(s - edges[j]))]
        print(f'  区間 {j:2d} ({p0[0]:4.1f},{p0[1]:4.1f}) 実 {ts[j]:.2f} 準 {tq[j]:.2f} 差 {ts[j] - tq[j]:+.2f}  平均速 {vv[mm].mean() if mm.any() else 0:.2f}  横G最大 {np.abs(vv[mm] * wz[mm]).max() if mm.any() else 0:.1f}')
