#!/usr/bin/env python3
"""bag から走行の時系列を出す。LiDAR の左右の壁 (直線当てはめ) から、通路に対する横位置と向きも出す。
usage: bag_timeline.py <bag> [刻み秒=1.0] [scan トピック=/scan]"""
import sys, math, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]; step = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
scan_topic = sys.argv[3] if len(sys.argv) > 3 else '/scan'
want = {'/run', '/odom/reset', '/fusion/reloc_jump', '/fusion/odom', '/actuator_cmd', scan_topic,
        '/active_controller', '/odom', '/fusion/loc_doubt', '/fusion/state', '/route/status'}
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in want}
r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))


def wall(a, rr, side):
    """side=+1 左 / -1 右。横 30〜150 度の点に直線を当て、(距離, 壁に対する車の向き[deg]) を返す"""
    k = np.isfinite(rr) & (rr > 0.08) & (rr < 2.5) & (np.abs(a * side - math.pi / 2) < math.radians(50)) & (a * side > 0)
    if k.sum() < 40: return float('nan'), float('nan')
    x, y = rr[k] * np.cos(a[k]), rr[k] * np.sin(a[k])
    best, c = 0, None
    rng = np.random.default_rng(1)
    for _ in range(60):
        i, j = rng.choice(x.size, 2, replace=False)
        if abs(x[i] - x[j]) < 0.15: continue
        m = (y[i] - y[j]) / (x[i] - x[j]); b = y[i] - m * x[i]
        inl = np.abs(y - (m * x + b)) < 0.03
        if inl.sum() > best: best, c = inl.sum(), (m, b)
    if c is None or best < 0.35 * x.size: return float('nan'), float('nan')
    m, b = c
    return abs(b) / math.hypot(1, m), -math.degrees(math.atan(m))   # 壁が左へ開いていれば車は右を向いている


s = dict(fx=np.nan, fy=np.nan, fyaw=np.nan, fv=np.nan, ox=np.nan, oy=np.nan, steer=0.0, thr=0.0, ctrl='', front=np.nan,
         dl=np.nan, al=np.nan, dr=np.nan, ar=np.nan, doubt=False)
t0 = None; t_run = None; t_next = 0.0
def yaw(q): return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
print('  t[s]  融合(x, y, 向き)        /odom(x, y)   舵   スロ  正面  左壁(距離,向き)  右壁(距離,向き)  制御')
while r.has_next():
    topic, data, ts = r.read_next(); m = deserialize_message(data, types[topic]); t = ts * 1e-9
    if t0 is None: t0 = t
    if topic == '/run':
        if m.data and t_run is None: t_run = t; t_next = 0.0; print(f'--- /run true (bag {t-t0:.1f}s)')
        elif not m.data and t_run is not None: print(f'--- /run false ({t-t_run:.1f}s)')
    elif topic == '/odom/reset': print(f'--- /odom/reset (bag {t-t0:.1f}s)')
    elif topic == '/fusion/reloc_jump': print(f'--- 再位置決め (bag {t-t0:.1f}s) {[round(v, 2) for v in m.data]}')
    elif topic == '/fusion/odom':
        p = m.pose.pose; s.update(fx=p.position.x, fy=p.position.y, fyaw=yaw(p.orientation), fv=m.twist.twist.linear.x)
    elif topic == '/odom': s.update(ox=m.pose.pose.position.x, oy=m.pose.pose.position.y)
    elif topic == '/actuator_cmd': s.update(steer=m.steer_norm, thr=m.throttle_norm)
    elif topic == '/active_controller': s['ctrl'] = m.data
    elif topic == '/fusion/loc_doubt': s['doubt'] = m.data
    elif topic == scan_topic:
        rr = np.asarray(m.ranges, float); a = m.angle_min + np.arange(rr.size) * m.angle_increment
        k = np.isfinite(rr) & (rr > 0.06) & (np.abs(a) < math.radians(8))
        s['front'] = float(np.median(rr[k])) if k.sum() > 5 else 9.9
        if t_run is not None and t - t_run >= t_next - 1e-6 or (t_run is None and t - t0 >= t_next):
            s['dl'], s['al'] = wall(a, rr, +1); s['dr'], s['ar'] = wall(a, rr, -1)
            tt = (t - t_run) if t_run is not None else (t - t0)
            t_next = tt + step
            print(f'{"" if t_run else "w"}{tt:6.1f} ({s["fx"]:5.2f},{s["fy"]:5.2f},{s["fyaw"]:+5.0f}°) v{s["fv"]:+.2f} ({s["ox"]:5.2f},{s["oy"]:5.2f}) {s["steer"]:+.2f} {s["thr"]:+.2f} {s["front"]:5.2f}  '
                  f'({s["dl"]:4.2f},{s["al"]:+4.0f}°)  ({s["dr"]:4.2f},{s["ar"]:+4.0f}°)  {s["ctrl"]}{" 疑" if s["doubt"] else ""}')
        if t_run is not None and t_next == 0.0: pass
