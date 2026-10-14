#!/usr/bin/env python3
"""北東の角 (x >= 8.4, y >= 3.2) の通過を、入ってからの距離 0.3 m ごとに並べる (実機 truth_*.npz と sim の bag_*)。
usage: ne_cmp.py <truth.npz | bag_dir> ...   列: 入ってからの時間 / x y / 本当の速度 / 融合の速度 / スロットル / 舵 / 融合の位置の誤差"""
import sys, glob, math, numpy as np
def load(src):
    if src.endswith('.npz'):
        d = np.load(src); return d['t'], d['xs'], d['ys'], d['v'], d['v_fus'], d['thr'], d['steer'], d['x_fus'], d['y_fus']
    import sqlite3
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from minicar_msgs.msg import DriveCommand
    db = sqlite3.connect(glob.glob(src + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
    o = rd('/sim/odom_truth', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)); f = rd('/fusion/odom', Odometry, lambda m: (m.twist.twist.linear.x, m.pose.pose.position.x, m.pose.pose.position.y))
    a = rd('/actuator_cmd', DriveCommand, lambda m: (m.throttle_norm, m.steer_norm)); t = o[:, 0]
    return t, o[:, 1], o[:, 2], o[:, 3], np.interp(t, f[:, 0], f[:, 1]), np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2]), np.interp(t, f[:, 0], f[:, 2]), np.interp(t, f[:, 0], f[:, 3])
for src in [a for a in sys.argv[1:] if not a.startswith('--')]:
    t, x, y, v, vf, thr, st, xf, yf = load(src.rstrip('/')); v = np.where(np.isfinite(v), v, np.nan)
    idx = np.where((x >= 7.4) & (y >= 3.2))[0]; P = [g for g in np.split(idx, np.where(np.diff(idx) > 8)[0] + 1) if len(g) > 30]
    print('==', src, '通過', len(P))
    for g in (P[1:] if '--all' in sys.argv else P[1:3]):
        s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(x[g]), np.diff(y[g])))]); k0 = np.argmax(x[g] >= 8.4)
        print('  距離   時間    x     y     v   融合v  thr   舵   融合の位置−本当 (x, y)')
        for d in np.arange(-0.9, s[-1] - s[k0], 0.3):
            i = min(len(g) - 1, np.searchsorted(s, s[k0] + d)); j = g[i]
            print(f'  {d:+.1f}  {t[j] - t[g[k0]]:+.2f}  {x[j]:.2f}  {y[j]:.2f}  {v[j]:.2f}  {vf[j]:.2f}  {min(0.38, thr[j]):+.2f}  {st[j]:+.2f}   {xf[j] - x[j]:+.2f} {yf[j] - y[j]:+.2f}')
