#!/usr/bin/env python3
"""北東の角の箱 (x >= 9.2, 3.4 <= y < 5.3) の通過ごとの数字。usage: ne_box.py <truth.npz | bag_dir> ...
最大 x (東の壁は 10.30、L2/L3 の仕切りの先の斜めの壁は y 3.85 で x 10.14)・所要時間・最低速度・入口 (x 9.2) の速度。"""
import sys, glob, numpy as np, sqlite3, math
def load(src):
    if src.endswith('.npz'):
        d = np.load(src); return d['t'], d['xs'], d['ys'], d['v'], d['x_fus'], d['y_fus']
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    db = sqlite3.connect(glob.glob(src + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name): return np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for t, m in ((t, deserialize_message(d, Odometry)) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],)))])
    o = rd('/sim/odom_truth'); f = rd('/fusion/odom'); t = o[:, 0]
    return t, o[:, 1], o[:, 2], o[:, 3], np.interp(t, f[:, 0], f[:, 1]), np.interp(t, f[:, 0], f[:, 2])
for src in sys.argv[1:]:
    t, x, y, v, xf, yf = load(src.rstrip('/'))
    if len(t) < 100: continue
    idx = np.where((x >= 9.2) & (y >= 3.4) & (y < 5.3))[0]; P = [g for g in np.split(idx, np.where(np.diff(idx) > 8)[0] + 1) if t[g[-1]] - t[g[0]] > 0.5]
    for g in P:
        k = g[np.argmax(x[g])]
        print(f'{src.rstrip("/").split("/")[-1][:28]:28s} 最大 x {x[g].max():5.2f} (融合は {xf[k]:5.2f})  所要 {t[g[-1]] - t[g[0]]:.2f} s  最低 {np.nanpercentile(v[g], 10):.2f} m/s  入口 {np.nanmedian(v[g[:6]]):.2f} m/s')
