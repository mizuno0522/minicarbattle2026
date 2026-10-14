#!/usr/bin/env python3
"""直線の蛇行: 区間ごとの通過で、本当の向きの振れ幅 (最大−最小) と舵指令の標準偏差。
usage: weave.py <truth.npz | sim の bag ディレクトリ>...  (sim は /sim/odom_truth と /actuator_cmd)"""
import sys, glob, math, sqlite3
import numpy as np
BOX = dict(L2=(3.8, 1.9, 7.0, 3.3, math.pi), N=(2.6, 5.4, 8.0, 6.1, math.pi), L1=(2.4, 0.5, 7.0, 1.9, 0.0), L3=(3.8, 3.3, 7.6, 4.7, 0.0))


def load(p):
    if p.endswith('.npz'):
        d = np.load(p); m = d['v'] > 0.3
        return d['t'][m], d['x'][m], d['y'][m], d['yaw'][m], d['steer'][m]
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from minicar_msgs.msg import DriveCommand
    db = sqlite3.connect(glob.glob(p + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w), m.twist.twist.linear.x)
                  for t, m in ((t, deserialize_message(d, Odometry)) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/sim/odom_truth'],)))])
    a = np.array([(t / 1e9, deserialize_message(d, DriveCommand).steer_norm) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/actuator_cmd'],))])
    o = o[o[:, 4] > 0.3]
    st = np.interp(o[:, 0], a[:, 0], a[:, 1])
    return o[:, 0], o[:, 1], o[:, 2], o[:, 3], st


for p in sys.argv[1:]:
    t, x, y, yaw, st = load(p)
    out = []
    for nm, (x0, y0, x1, y1, h) in BOX.items():
        m = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1) & (np.abs(np.angle(np.exp(1j * (yaw - h)))) < 0.8)
        idx = np.where(m)[0]
        if len(idx) == 0:
            continue
        runs = np.split(idx, np.where(np.diff(idx) > 3)[0] + 1)
        sw, ss = [], []
        for r in runs:
            if t[r[-1]] - t[r[0]] < 0.5:
                continue
            e = np.degrees(np.angle(np.exp(1j * (yaw[r] - h))))
            sw.append(e.max() - e.min()); ss.append(np.std(st[r]))
        if sw:
            out.append(f'{nm} 振れ {np.median(sw):4.1f}° (最大 {max(sw):4.1f}) 舵σ {np.median(ss):.3f} n{len(sw)}')
    print(p.split('/')[-1][:28].ljust(28), ' | '.join(out))
