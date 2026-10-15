#!/usr/bin/env python3
"""sim の録画 (run.sh の bag_*) から、走行中の舵の指令の使い方を出す: |舵| の 99% 点・最大、上限の 95% 以上に張り付いた時間の割合、
張り付いた場所 (本当の位置の中央値)。usage: steer_use.py <limit> <bag_dir> ..."""
import sys, glob, os, numpy as np, sqlite3
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from minicar_msgs.msg import DriveCommand
lim = float(sys.argv[1])
for src in sys.argv[2:]:
    src = src.rstrip('/')
    db = sqlite3.connect(glob.glob(src + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
    o = rd('/sim/odom_truth', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
    a = rd('/actuator_cmd', DriveCommand, lambda m: (m.steer_norm, m.throttle_norm))
    v = np.interp(a[:, 0], o[:, 0], o[:, 3]); mv = v > 0.3; s = a[mv, 1]
    sat = np.abs(s) >= 0.95 * lim
    x = np.interp(a[mv, 0], o[:, 0], o[:, 1])[sat]; y = np.interp(a[mv, 0], o[:, 0], o[:, 2])[sat]
    where = ''
    if sat.any():
        # 0.5 m のます目で数の多い順に 3 か所
        k, c = np.unique(np.stack([np.round(x * 2) / 2, np.round(y * 2) / 2], 1), axis=0, return_counts=True)
        where = ' '.join(f'({kx:.1f},{ky:.1f}){n}' for (kx, ky), n in sorted(zip(map(tuple, k), c), key=lambda z: -z[1])[:3])
    print(f'{os.path.basename(src):26s} |舵|99%={np.percentile(np.abs(s), 99):.2f} max={np.abs(s).max():.2f} 張り付き={100 * sat.mean():4.1f}% 左{100*(s>=0.95*lim).mean():4.1f}/右{100*(s<=-0.95*lim).mean():4.1f}  {where}')
