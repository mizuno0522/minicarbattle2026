#!/usr/bin/env python3
"""地図照合の採否の決め方を録画で比べる。usage: match_probe2.py <bag ...> (truth_<bag>.npz が要る)。結果は match_probe2.npz にも残す
スキャンごと (0.1 s おき) に融合の姿勢から探索し、探索結果の「本当の姿勢」からの誤差を進行方向・横方向に分けて出す。
  fit      いまの適合度 (頭打ちした距離の二乗平均から)。採用は 0.55 以上
  inl      探索結果で壁から 0.10 m 以内に乗る点の割合
  obs_a/l  探索結果を進行方向 / 横方向へ ±0.12 m ずらしたときのコストの増え (小さい側)。小さい = その方向は決まらない"""
import sys, os, glob, math, sqlite3, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_fusion/scripts'); sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from scan_match import ScanMatcher, DistanceField, scan_to_points
from course import WALLS_M
H = os.path.dirname(os.path.abspath(__file__)); M = ScanMatcher(DistanceField(WALLS_M, res=0.02)); R = []
for B in [a.rstrip('/') for a in sys.argv[1:]]:
    d = np.load(f'{H}/truth_{os.path.basename(B)}.npz'); T = d['t']; res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys'])
    db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)) for t, m in ((t, deserialize_message(x, Odometry)) for t, x in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/fusion/odom'],)))])
    oy = np.unwrap(o[:, 3]); last = 0
    for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
        m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        i = np.searchsorted(T, t)
        if i >= len(T) or abs(T[i] - t) > 0.02 or d['inl'][i] < 0.5 or res[i] > 0.08 or t - last < 0.1: continue
        last = t; ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        pts = scan_to_points(ang, np.asarray(m.ranges, float), m.range_max, min_range=max(0.05, m.range_min), stride=max(1, int(round(math.radians(1.0) / m.angle_increment))))
        tr = (d['xs'][i], d['ys'][i], d['yaw'][i]); c, s = math.cos(tr[2]), math.sin(tr[2])
        p0 = (np.interp(t, o[:, 0], o[:, 1]), np.interp(t, o[:, 0], o[:, 2]), np.interp(t, o[:, 0], oy)); p, c0, fit = M.search(p0, pts)
        cp, sp = math.cos(p[2]), math.sin(p[2]); mx = p[0] + pts[:, 0] * cp - pts[:, 1] * sp; my = p[1] + pts[:, 0] * sp + pts[:, 1] * cp
        inl = float(np.mean(M.f.lookup(mx, my) < 0.10))
        oa = min(M.cost((p[0] + k * cp, p[1] + k * sp, p[2]), pts) for k in (-0.12, 0.12)) - c0
        ol = min(M.cost((p[0] - k * sp, p[1] + k * cp, p[2]), pts) for k in (-0.12, 0.12)) - c0
        e0 = (p0[0] - tr[0], p0[1] - tr[1]); e1 = (p[0] - tr[0], p[1] - tr[1])
        R.append((tr[0], tr[1], fit, inl, oa, ol, e0[0] * c + e0[1] * s, -e0[0] * s + e0[1] * c, e1[0] * c + e1[1] * s, -e1[0] * s + e1[1] * c,
                  math.hypot(p[0] - p0[0], p[1] - p0[1]), (p[2] - tr[2] + math.pi) % (2 * math.pi) - math.pi, (p0[2] - tr[2] + math.pi) % (2 * math.pi) - math.pi))
R = np.array(R); np.save(f'{H}/match_probe2.npy', R); print('スキャン', len(R))
