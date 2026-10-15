#!/usr/bin/env python3
"""sim の bag の真の軌跡を坂の開口のまわりで描く (2026-10-15)。usage: trace_gap.py out.png route_name bag ..."""
import sys, glob, sqlite3, numpy as np, yaml
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts'); import course
out, rn = sys.argv[1], sys.argv[2]
fig, ax = plt.subplots(figsize=(10, 7))
c = course.default_course(use_shortcut=False)
for w in c.walls: ax.plot([w[0], w[2]], [w[1], w[3]], 'k-', lw=2)
P = np.asarray(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))[rn]['waypoints']); ax.plot(P[:, 0], P[:, 1], 'g--', lw=2, label=rn)
for b in sys.argv[3:]:
    db = sqlite3.connect(glob.glob(b + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(m.pose.pose.position.x, m.pose.pose.position.y) for m in (deserialize_message(d, Odometry) for (d,) in db.execute('select data from messages where topic_id=?', (tp['/sim/odom_truth'],)))])
    ax.plot(o[:, 0], o[:, 1], lw=0.8, label=b.rstrip('/').split('/')[-1])
ax.set_xlim(5.5, 10.4); ax.set_ylim(0.5, 5.0); ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(fontsize=8)
fig.savefig(out, dpi=80, bbox_inches='tight')
