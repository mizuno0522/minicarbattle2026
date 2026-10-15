#!/usr/bin/env python3
"""sim の録画で、箱 (x0,y0,x1,y1) の中の本当の速さの最大・95% 点と、箱の外の最大を出す。usage: zone_speed.py x0,y0,x1,y1 <bag...>"""
import sys, glob, os, numpy as np, sqlite3
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
x0, y0, x1, y1 = map(float, sys.argv[1].split(','))
for src in sys.argv[2:]:
    src = src.rstrip('/')
    db = sqlite3.connect(glob.glob(src + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in
                  (deserialize_message(d, Odometry) for (d,) in db.execute('select data from messages where topic_id=?', (tp['/sim/odom_truth'],)))])
    m = (o[:, 0] >= x0) & (o[:, 0] <= x1) & (o[:, 1] >= y0) & (o[:, 1] <= y1)
    print(f'{os.path.basename(src):24s} 箱の中 最大 {o[m, 2].max():.2f} / 95% {np.percentile(o[m, 2], 95):.2f}   箱の外 最大 {o[~m, 2].max():.2f}')
