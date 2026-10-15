#!/usr/bin/env python3
"""sim の録画で L1 の直線 (x 2.5〜8.0、y < 1.9) の通過ごとの本当の y の最小・振れ幅 (最大−最小) を出す。発進の通過は除く。
usage: l1_weave.py <bag...>"""
import sys, glob, os, numpy as np, sqlite3
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
for src in sys.argv[1:]:
    src = src.rstrip('/')
    db = sqlite3.connect(glob.glob(src + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in
                  (deserialize_message(d, Odometry) for (d,) in db.execute('select data from messages where topic_id=? order by timestamp', (tp['/sim/odom_truth'],)))])
    L1 = (o[:, 1] < 1.9) & (o[:, 0] > 2.5) & (o[:, 0] < 8.0) & (o[:, 2] > 0.5)
    idx = np.where(L1)[0]; gs = [g for g in np.split(idx, np.where(np.diff(idx) > 5)[0] + 1) if len(g) > 20][1:]
    ymin = [o[g, 1].min() for g in gs]; amp = [np.ptp(o[g, 1]) for g in gs]
    print(f'{os.path.basename(src):18s} 通過 {len(gs)}  y 最小 {min(ymin):.2f} (中央 {np.median(ymin):.2f})  振れ幅 中央 {np.median(amp):.2f} 最大 {max(amp):.2f}')
