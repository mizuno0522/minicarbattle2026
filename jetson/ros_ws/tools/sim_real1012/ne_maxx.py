#!/usr/bin/env python3
"""北東の角の膨らみ: sim の bag (/sim/odom_truth) から周ごとの最大 x とその場所の y・速度。usage: ne_maxx.py <bag ディレクトリ>..."""
import sys, glob, math, sqlite3
import numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
for p in sys.argv[1:]:
    db = sqlite3.connect(glob.glob(p + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(t/1e9, m.pose.pose.position.x, m.pose.pose.position.y, 2*math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w), m.twist.twist.linear.x)
        for t, m in ((t, deserialize_message(d, Odometry)) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/sim/odom_truth'],)))])
    m = (o[:,2] > 4.5) & (o[:,2] < 6.2) & (o[:,1] > 8.5)
    t = o[m]; laps = np.split(t, np.where(np.diff(t[:,0]) > 3)[0] + 1)
    print(p, ' | '.join('maxx %.3f @y %.2f v %.2f' % (L[:,1].max(), L[L[:,1].argmax(),2], L[L[:,1].argmax(),4]) for L in laps))
