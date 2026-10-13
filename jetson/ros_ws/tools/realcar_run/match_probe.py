#!/usr/bin/env python3
"""録画のスキャンごとに、融合の地図照合 (ScanMatcher) がどう答えるかを机上で出す。usage: match_probe.py <bag> (truth_<bag>.npz が要る)
  本当の姿勢での適合度 (地図と実物が合っていれば高いはず) / 融合の姿勢から探索した結果の適合度・補正量・採用されるか"""
import sys, os, glob, math, sqlite3, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_fusion/scripts'); sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from scan_match import ScanMatcher, DistanceField, scan_to_points
from course import WALLS_M
B = sys.argv[1].rstrip('/'); H = os.path.dirname(os.path.abspath(__file__)); d = np.load(f'{H}/truth_{os.path.basename(B)}.npz')
M = ScanMatcher(DistanceField(WALLS_M, res=0.02))
db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
o = np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)) for t, m in ((t, deserialize_message(x, Odometry)) for t, x in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/fusion/odom'],)))])
oy = np.unwrap(o[:, 3]); T = d['t']; R = []
for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
    m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    i = np.searchsorted(T, t)
    if i >= len(T) or abs(T[i] - t) > 0.02 or d['inl'][i] < 0.5 or len(R) and t - R[-1][0] < 0.1: continue
    ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
    pts = scan_to_points(ang, np.asarray(m.ranges, float), m.range_max, min_range=max(0.05, m.range_min), stride=max(1, int(round(math.radians(1.0) / m.angle_increment))))
    tr = (d['xs'][i], d['ys'][i], d['yaw'][i]); ft = max(0.0, 1.0 - math.sqrt(M.cost(tr, pts)) / M.max_corr)
    p0 = (np.interp(t, o[:, 0], o[:, 1]), np.interp(t, o[:, 0], o[:, 2]), np.interp(t, o[:, 0], oy)); p, c, fit = M.search(p0, pts)
    R.append((t, tr[0], tr[1], ft, fit, math.hypot(p[0] - p0[0], p[1] - p0[1]), math.hypot(p0[0] - tr[0], p0[1] - tr[1]), math.hypot(p[0] - tr[0], p[1] - tr[1]), abs(d['wz'][i])))
R = np.array(R); x, y = R[:, 1], R[:, 2]
Z = [('L1', (y < 1.9) & (x >= 2.5) & (x < 8.0)), ('東 入口', (x >= 8.0) & (y < 1.9)), ('東 出口', (x >= 8.0) & (y >= 1.9) & (y < 3.2)), ('L2 前半', (y >= 1.9) & (y < 3.4) & (x >= 6.2) & (x < 8.0)), ('L2 後半', (y >= 1.9) & (y < 3.4) & (x >= 4.4) & (x < 6.2)),
     ('真ん中の U', (x < 4.4) & (x >= 1.75) & (y >= 1.9) & (y < 4.75)), ('L3', (y >= 3.4) & (y < 4.9) & (x >= 4.4) & (x < 8.4)), ('北東の角', (x >= 8.4) & (y >= 3.2)), ('北の直線', (y >= 4.9) & (x >= 1.5) & (x < 8.4)), ('西の外周', (x < 1.75) | ((x < 2.5) & (y < 1.9)))]
print(os.path.basename(B), f'スキャン {len(R)} 枚 (0.1 s おき)。採用の条件: 適合度 >= 0.55・補正 <= 0.6 m')
print('区間        本当の姿勢での適合度 中央 (0.55 未満の割合) | 融合の姿勢から探索: 適合度 中央  不採用の割合  | 融合の誤差 中央 → 探索後の誤差 中央 [m]')
for nm, k in Z:
    if k.sum() < 5: continue
    print(f'{nm:8s}  {np.median(R[k, 3]):.2f} ({100 * np.mean(R[k, 3] < 0.55):3.0f}%)                          | {np.median(R[k, 4]):.2f}   {100 * np.mean((R[k, 4] < 0.55) | (R[k, 5] > 0.6)):3.0f}%      | {np.median(R[k, 6]):.2f} → {np.median(R[k, 7]):.2f}   ({k.sum()} 枚)')
