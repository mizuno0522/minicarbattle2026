#!/usr/bin/env python3
"""走行の bag を 0.5 秒刻みの表にする (発進からの秒)。スタック判定の前後で、指令・PWM・見積もり車輪速・融合の速度・
LiDAR の景色の動き (0.5 秒前のスキャンとの差の中央値) を並べて見る。 usage: run_timeline.py <bag> [t0 t1]"""
import sys, glob, math, bisect, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
b = sys.argv[1]; T0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0; T1 = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
want = ['/run', '/fusion/odom', '/vehicle_status', '/actuator_cmd', '/fusion/stalled', '/active_controller', '/scan_raw',
        '/behavior/stuck', '/arbiter/speed_target', '/surface_state/fast', '/imu/yaw_rate', '/rosout']
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=b, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in want}
r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
D = {k: [] for k in types}
while r.has_next():
    k, raw, t = r.read_next(); D[k].append((t * 1e-9, deserialize_message(raw, types[k])))
t_run = [t for t, m in D['/run'] if m.data][-1 if '--last' in sys.argv else 0]
t_end = next((t for t, m in D['/run'] if not m.data and t > t_run), t_run + 400)
def at(k, t):
    L = D[k]; i = bisect.bisect_right([x[0] for x in L], t) - 1 if False else None
    return None
idx = {k: [x[0] for x in v] for k, v in D.items()}
def last(k, t):
    i = bisect.bisect_right(idx[k], t) - 1
    return D[k][i][1] if i >= 0 else None
def rng(k, a, c): return [m for t, m in D[k][bisect.bisect_left(idx[k], a):bisect.bisect_right(idx[k], c)]]
def scan_xy(m):
    rr = np.asarray(m.ranges, float); an = m.angle_min + np.arange(rr.size) * m.angle_increment
    return rr, an
print('  t   融合(x,y)      v融合 v車輪見積 目標v  thr指令 thrPWM steer 景色差mm ヨー度/s 止 行動     路面')
t = t_run + max(T0, 0.5)
while t < min(t_end, t_run + T1):
    o = last('/fusion/odom', t); vs = last('/vehicle_status', t); st = last('/fusion/stalled', t); c = last('/active_controller', t)
    ac = rng('/actuator_cmd', t - 0.5, t); sp = last('/arbiter/speed_target', t); sf = last('/surface_state/fast', t)
    s1 = last('/scan_raw', t); s0 = last('/scan_raw', t - 0.5); wz = rng('/imu/yaw_rate', t - 0.5, t)
    dm = float('nan')
    if s0 is not None and s1 is not None:
        a, an = scan_xy(s0); c2, _ = scan_xy(s1); ok = np.isfinite(a) & np.isfinite(c2) & (a > 0.1) & (c2 > 0.1) & (a < 6) & (np.abs(an) < math.radians(60))
        if ok.sum() > 50: dm = float(np.median(np.abs(a[ok] - c2[ok])) * 1000)
    thr = np.mean([m.throttle_norm for m in ac]) if ac else float('nan'); ste = np.mean([m.steer_norm for m in ac]) if ac else float('nan')
    sfs = (getattr(sf, 'data', None) if sf is not None else '')
    spv = getattr(sp, 'data', float('nan')) if sp is not None else float('nan')
    print(f'{t - t_run:5.1f} ({o.pose.pose.position.x:5.2f},{o.pose.pose.position.y:5.2f}) {o.twist.twist.linear.x:+5.2f} {vs.wheel_speed_mps:+5.2f}    {spv if isinstance(spv, float) else float("nan"):+5.2f}  {thr:+5.2f}  {vs.throttle_pwm_us:4d} {ste:+5.2f} {dm:7.0f} {math.degrees(np.mean([m.data for m in wz])) if wz else float("nan"):+7.1f}  {"★" if st is not None and st.data else " "} {c.data if c else "":9s} {sfs}')
    t += 0.5
