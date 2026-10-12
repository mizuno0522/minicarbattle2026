#!/usr/bin/env python3
"""直線での蛇行 (舵の振れ・ヨーレート・横加速度) と走った距離を出す (閉じた bag)。usage: smooth_stat.py <bag>"""
import sqlite3, glob, sys, numpy as np, math
from rclpy.serialization import deserialize_message
from minicar_msgs.msg import DriveCommand
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
db = sqlite3.connect('file:' + sorted(glob.glob(sys.argv[1] + '/*.db3'))[-1] + '?mode=ro', uri=True)
tp = {n: i for i, n in db.execute('select id,name from topics')}
def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
o = rd('/fusion/odom', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)))
a = rd('/actuator_cmd', DriveCommand, lambda m: (m.throttle_norm, m.steer_norm))
w = rd('/imu/yaw_rate', Float32, lambda m: (m.data,)); la = rd('/imu/lateral_accel', Float32, lambda m: (m.data,))
mv = o[np.abs(o[:, 3]) > 0.5]; gaps = np.where(np.diff(mv[:, 0]) > 3.0)[0]
st = [mv[0, 0]] + [mv[g + 1, 0] for g in gaps]; en = [mv[g, 0] for g in gaps] + [mv[-1, 0]]
Z = [('L1 直線', lambda x, y: (y < 1.9) & (x >= 3.5) & (x < 7.5)), ('L2 直線', lambda x, y: (y >= 1.9) & (y < 3.3) & (x >= 3.8) & (x < 7.5)),
     ('L3 直線', lambda x, y: (y >= 3.5) & (y < 4.8) & (x >= 4.0) & (x < 8.0)), ('北の直線', lambda x, y: (y >= 5.0) & (x >= 2.5) & (x < 8.0))]
for s, e in zip(st, en):
    if e - s < 15: continue
    k = (o[:, 0] >= s) & (o[:, 0] <= e); t = o[k, 0]; x = o[k, 1]; y = o[k, 2]; v = o[k, 3]; yaw = np.unwrap(o[k, 4]); dt = np.diff(t, append=t[-1])
    S = np.interp(t, a[:, 0], a[:, 2]); TH = np.interp(t, a[:, 0], a[:, 1]); W = np.interp(t, w[:, 0], w[:, 1]); LA = np.interp(t, la[:, 0], la[:, 1])
    print(f'=== 走行 {e - s:.1f} s、融合の速度から出した距離 {np.sum(np.abs(v) * dt):.1f} m (参照線 1 周 37.8 m)')
    print('区間      時間[s] 平均速度  舵の振れ(sd)  舵の反転[回/s]  ヨーレート rms[度/s]  向きの振れ幅[度]  横加速度 rms  スロットルの反転[回/s]')
    for nm, f in Z:
        m = f(x, y)
        if m.sum() < 20: continue
        T = dt[m].sum(); sm = S[m]; rev = np.sum(np.diff(np.sign(sm[np.abs(sm) > 0.05])) != 0) / T
        thr = TH[m]; trev = np.sum(np.diff(np.sign(thr[np.abs(thr) > 0.03])) != 0) / T
        # 向きの振れ幅: 区間の向きから 1 次の傾向を引いた残りの 5〜95% 幅
        idx = np.where(m)[0]; segs = np.split(idx, np.where(np.diff(idx) > 5)[0] + 1); amp = []
        for sg in segs:
            if len(sg) < 15: continue
            r = yaw[sg] - np.polyval(np.polyfit(t[sg], yaw[sg], 1), t[sg]); amp.append(np.percentile(r, 95) - np.percentile(r, 5))
        print(f'{nm:8s} {T:6.1f}  {np.sum(v[m] * dt[m]) / T:5.2f}     {sm.std():.2f}          {rev:4.1f}           {math.degrees(np.sqrt(np.mean(W[m] ** 2))):5.0f}              {math.degrees(np.mean(amp)) if amp else float("nan"):4.0f}          {np.sqrt(np.mean(LA[m] ** 2)):.1f}          {trev:4.1f}')
