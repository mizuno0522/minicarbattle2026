#!/usr/bin/env python3
"""区間ごとの通過時間・平均速度・最低速度を、実機 (scan_truth.py の truth_*.npz) と sim (run.sh の bag_*) で並べる。
usage: sector_cmp.py <truth.npz | bag_dir> ...
区間は 1 回の通過 (0.4 s 以上続いた滞在) ごとに数え、通過の中央値を出す。位置と速度は、実機は LiDAR を地図に当て直した値、
sim は /sim/odom_truth。融合の速度と本当の速度の比も出す。"""
import sys, os, glob, math, numpy as np
Z = [('L1 直線', lambda x, y: (y < 1.9) & (x >= 2.5) & (x < 8.0)), ('東の折り返し', lambda x, y: (x >= 8.0) & (y < 3.2)), ('L2 直線', lambda x, y: (y >= 1.9) & (y < 3.4) & (x >= 4.4) & (x < 8.0)),
     ('真ん中の U', lambda x, y: (x < 4.4) & (x >= 1.75) & (y >= 1.9) & (y < 4.75)), ('L3 直線', lambda x, y: (y >= 3.4) & (y < 4.9) & (x >= 4.4) & (x < 8.4)), ('北東の角', lambda x, y: (x >= 8.4) & (y >= 3.2)),
     ('北の直線', lambda x, y: (y >= 4.9) & (x >= 1.5) & (x < 8.4)), ('西の外周', lambda x, y: (x < 1.75) | ((x < 2.5) & (y < 1.9)))]
def load(src):
    if src.endswith('.npz'):
        d = np.load(src); return d['t'], d['xs'], d['ys'], d['v'], d['v_fus'], np.abs(d['wz'] * d['v'])
    import sqlite3
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32
    db = sqlite3.connect(glob.glob(src + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
    o = rd('/sim/odom_truth', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)); f = rd('/fusion/odom', Odometry, lambda m: (m.twist.twist.linear.x,))
    w = rd('/imu/yaw_rate', Float32, lambda m: (m.data,))
    k = np.arange(len(o))[np.argmax(o[:, 3] > 0.05):]; o = o[k]
    return o[:, 0], o[:, 1], o[:, 2], o[:, 3], np.interp(o[:, 0], f[:, 0], f[:, 1]), np.abs(np.interp(o[:, 0], w[:, 0], w[:, 1]) * o[:, 3])
R = {}
for src in sys.argv[1:]:
    t, x, y, v, vf, ay = load(src.rstrip('/')); nm = os.path.basename(src.rstrip('/')).replace('truth_20261012_', '実機 ').replace('_qualify.npz', '').replace('bag_', 'sim ')
    dt = np.diff(t, prepend=t[0]); dt[dt > 0.2] = 0; zid = np.full(len(t), -1)
    for i, (_, f) in enumerate(Z):
        m = f(x, y) & (zid < 0); zid[m] = i
    rows = []
    for i in range(len(Z)):
        idx = np.where(zid == i)[0]; vis = []
        if len(idx):
            for g in np.split(idx, np.where(np.diff(idx) > 8)[0] + 1):
                d = dt[g].sum(); ok = np.isfinite(v[g])
                if d >= 0.4 and ok.sum() > 3: vis.append((d, np.nansum(v[g] * dt[g]) / max(1e-6, dt[g][ok].sum()), np.nanpercentile(v[g], 5)))
        vis = vis[1:] if len(vis) > 2 else vis          # 最初の通過は発進を含むので外す
        rows.append(tuple(np.median(np.array(vis), 0)) + (len(vis),) if vis else (float('nan'),) * 3 + (0,))
    mv = np.isfinite(v) & (v > 0.5)
    R[nm] = (rows, np.nansum(vf * dt) / np.nansum(np.where(np.isfinite(v), v, 0) * dt), np.percentile(ay[mv], [95, 99]), np.nanpercentile(v, 95))
names = list(R)
print(f'{"":10s}' + ''.join(f'{n:>24s}' for n in names))
for i, (zn, _) in enumerate(Z):
    print(f'{zn:10s}' + ''.join(f'  {R[n][0][i][0]:5.2f}s 平均{R[n][0][i][1]:4.2f} 最低{R[n][0][i][2]:4.2f}' for n in names))
print(f'{"1 周の合計":8s}' + ''.join(f'  {sum(r[0] for r in R[n][0]):5.2f}s{"":18s}' for n in names))
print(f'{"融合/本当 (距離)":8s}' + ''.join(f'  {R[n][1]:5.2f}{"":19s}' for n in names))
print(f'{"横加速度":8s}' + ''.join(f'  95% {R[n][2][0]:.1f} / 99% {R[n][2][1]:.1f}{"":7s}' for n in names))
print(f'{"速度 95%":8s}' + ''.join(f'  {R[n][3]:5.2f}{"":19s}' for n in names))
