#!/usr/bin/env python3
"""北東角 (上の東行き車線 y≈4、x≈8.3) の自己位置トラップを録画で調べる。usage: ne_trap_probe.py <bag> [t_from t_to (発進からの秒)]
スキャンごと (0.25 s おき) に、融合の姿勢 / 正面の距離から逆算した実位置 (東端の壁 x≈10.38 - 正面) で照合し、
x 方向のコストの谷が地図 (足した壁あり / なし) でどこにあるかを出す。"""
import sys, glob, math, sqlite3, numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_fusion/scripts'); sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from scan_match import ScanMatcher, DistanceField, scan_to_points
from course import WALLS_M
cfg = yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_fusion/config/fusion.yaml'))
P = next(iter(cfg.values()))['ros__parameters']; ex = P['match_extra_walls']
EXTRA = [tuple(ex[i:i + 4]) for i in range(0, len(ex), 4)]
MAPS = {'足した壁あり': ScanMatcher(DistanceField(list(WALLS_M) + EXTRA, res=0.02)),
        '足した壁なし': ScanMatcher(DistanceField(list(WALLS_M), res=0.02))}
X_EAST = 10.38
B = sys.argv[1].rstrip('/'); a, b = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (0, 1e9)
db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
q = lambda name: db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))
runs = [t / 1e9 for t, d in q('/run') if deserialize_message(d, Bool).data]
starts = [runs[0]] + [r for p, r in zip(runs, runs[1:]) if r - p > 5.0]
o = np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))
              for t, m in ((t, deserialize_message(d, Odometry)) for t, d in q('/fusion/odom'))])
print('発進', [f'{s - starts[0]:.1f}' for s in starts])
last = -1
for ts, data in q('/scan'):
    t = ts / 1e9; t0 = max([s for s in starts if s <= t], default=starts[0]); tr = t - t0
    if not (a <= tr <= b) or t - last < 0.25: continue
    i = min(len(o) - 1, np.searchsorted(o[:, 0], t)); x, y, yaw = o[i, 1:]
    if not (y > 3.4 and 7.0 < x < 10.2 and abs(yaw) < 0.5): continue
    last = t; m = deserialize_message(data, LaserScan)
    ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment; r = np.asarray(m.ranges, float)
    k = np.isfinite(r) & (r > 0.03) & (np.abs(ang) < math.radians(3)); front = float(np.median(r[k])) if k.any() else float('nan')
    xt = X_EAST - front * math.cos(yaw)
    pts = scan_to_points(ang, r, m.range_max, min_range=max(0.05, m.range_min), stride=max(1, int(round(math.radians(1.0) / m.angle_increment))))
    out = [f'{tr:6.2f}s 融合 ({x:5.2f},{y:5.2f},{math.degrees(yaw):+4.0f}°) 正面 {front:4.2f} → 実 x≈{xt:5.2f}']
    for name, M in MAPS.items():
        p0 = (x, y, yaw); pd = M.drop_beyond(p0, pts, 0.4)
        p, c, fit = M.search(p0, pd)
        xs = np.arange(7.6, 10.21, 0.05)
        cs = np.array([M.cost((xx, p[1], p[2]), M.drop_beyond((xx, p[1], p[2]), pts, 0.4)) for xx in xs])
        loc = [xs[j] for j in range(1, len(xs) - 1) if cs[j] <= cs[j - 1] and cs[j] <= cs[j + 1]]
        fit_t = 1 - math.sqrt(M.cost((xt, p[1], p[2]), M.drop_beyond((xt, p[1], p[2]), pts, 0.4))) / M.max_corr
        out.append(f'| {name}: 照合 dx {p[0] - x:+.2f} fit {fit:.2f} / 実 x の fit {fit_t:.2f} / x の谷 ' + ','.join(f'{v:.2f}' for v in loc))
    print(' '.join(out), flush=True)
