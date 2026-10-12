#!/usr/bin/env python3
"""直線で「加速 → ブレーキ」を 1 本走り、LiDAR の正面距離から実速度と減速度を測る (2.4 m/s の周回の前の較正)。
生のスロットルで加速し、正面の壁まで --brake-at に来たら --brake をかけ、止まったら中立。向きはジャイロの積分で保つ。
usage: brake_cal.py --throttle 0.29 --brake -0.20 [--brake-at 4.5] [--max-time 8]   (cmd_arbiter は止めておく)
結果は brake_cal.csv に 1 行追記、生の系列は brake_cal_<時刻>.csv。戻すのは back_to_start.py --front <開始の距離>"""
import argparse, math, os, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Bool
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from minicar_msgs.msg import DriveCommand
ap = argparse.ArgumentParser()
ap.add_argument('--throttle', type=float, required=True); ap.add_argument('--brake', type=float, required=True)
ap.add_argument('--brake-at', type=float, default=4.5); ap.add_argument('--max-time', type=float, default=8.0)
ap.add_argument('--check', action='store_true')        # 動かさずに正面・横・融合の位置だけ見る
ap.add_argument('--hard-at', type=float, default=1.6)       # ここまで来たら --brake に関係なく強いブレーキ
a = ap.parse_args()
if not (0.0 < a.throttle <= 0.35 and -0.6 <= a.brake <= 0.0): raise SystemExit('★ throttle は 0〜0.35、brake は -0.6〜0')
S = os.path.dirname(os.path.abspath(__file__))
rclpy.init(); n = rclpy.create_node('brake_cal'); st = dict(front=None, side=9.9, wz=0.0, t_scan=0.0, t_front=0.0, new=False, ox=float('nan'), oy=float('nan'), ov=float('nan'))
def cb(m):
    r = np.asarray(m.ranges, float); ang = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.03) & (r < 30.0); k = ok & (np.abs(ang) < math.radians(3))   # 65.53 m は反射なし
    if k.sum() >= 5: st['front'] = float(np.median(r[k])); st['new'] = True; st['t_front'] = time.monotonic()
    s = ok & (np.abs(np.abs(ang) - math.pi / 2) < math.radians(20))
    st['side'] = float(np.min(r[s])) if s.any() else 9.9; st['t_scan'] = time.monotonic()
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
n.create_subscription(Float32, '/imu/yaw_rate', lambda m: st.update(wz=m.data), 20)
n.create_subscription(Odometry, '/fusion/odom', lambda m: st.update(ox=m.pose.pose.position.x, oy=m.pose.pose.position.y, ov=m.twist.twist.linear.x), 10)
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)
def send(thr, steer):
    m = DriveCommand(); m.source = 'brake_cal'; m.use_raw_throttle = True
    m.throttle_norm = float(thr); m.steer_norm = float(steer); pub.publish(m)
def slope(rows, t_from, t_to):
    """正面距離の時間変化 (近づく向きを正) を最小二乗で"""
    k = [(r[0], r[1]) for r in rows if t_from <= r[0] <= t_to]
    if len(k) < 4: return float('nan')
    t, f = np.array(k).T; return float(-np.polyfit(t, f, 1)[0])
t = time.monotonic()
while st['front'] is None and time.monotonic() - t < 3: rclpy.spin_once(n, timeout_sec=0.05)
if st['front'] is None: print('★ /scan が来ない'); raise SystemExit(2)
f0 = st['front']
# 融合の位置をスタートへ戻す (run_watch と同じ)。正面は 1 秒ぶんの読みのばらつきも見る
n.create_publisher(Bool, '/odom/reset', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)).publish(Bool(data=True))
fs = []; t = time.monotonic()
while time.monotonic() - t < 1.0:
    rclpy.spin_once(n, timeout_sec=0.02)
    if st['new']: st['new'] = False; fs.append(st['front'])
f0 = float(np.median(fs)) if fs else f0; spread = (max(fs) - min(fs)) if fs else 9.9
print(f'正面 {f0:.2f} m (1 秒のばらつき {spread:.2f} m、{len(fs)} 回)、横 {st["side"]:.2f} m、融合 ({st["ox"]:.2f}, {st["oy"]:.2f})', flush=True)
if len(fs) < 25 or spread > 0.4: print('★ 正面の読みが不安定 (前に人や物がある?)。発進しない'); raise SystemExit(2)
if a.check: raise SystemExit(0)
if f0 < a.brake_at + 1.5: print(f'★ 正面 {f0:.2f} m では加速の距離が足りない (brake-at {a.brake_at} + 1.5 m 以上)'); raise SystemExit(2)
print(f'開始: 正面 {f0:.2f} m、スロットル {a.throttle:+.2f} → 正面 {a.brake_at:.1f} m でブレーキ {a.brake:+.2f}', flush=True)
rows = []; yaw = 0.0; phase = 'accel'; why = '時間切れ'; t_brake = t_stop = None; t0 = tp = time.monotonic()
try:
    while time.monotonic() - t0 < a.max_time:
        rclpy.spin_once(n, timeout_sec=0.01); now = time.monotonic(); yaw += st['wz'] * (now - tp); tp = now; t = now - t0
        thr = a.throttle if phase == 'accel' else a.brake if phase == 'brake' else 0.0
        if st['front'] < a.hard_at and phase != 'done': thr = min(thr, -0.5); why = f'壁が近い ({st["front"]:.2f} m) → 強いブレーキ'
        if st['new']: st['new'] = False; rows.append((t, st['front'], thr, yaw, phase, st['ox'], st['oy'], st['ov']))
        if phase == 'accel' and st['front'] <= a.brake_at: phase = 'brake'; t_brake = t
        if phase == 'accel' and (st['side'] < 0.15 or abs(yaw) > math.radians(20)):
            phase = 'brake'; t_brake = t; why = f'中断 (横 {st["side"]:.2f} m、向き {math.degrees(yaw):+.0f} 度)'
        if now - st['t_scan'] > 0.3 or now - st['t_front'] > 0.4: why = 'スキャン (正面) が途絶えた'; break
        # 止まった (0.3 秒の変化が 0.1 m/s 未満) ら中立。ブレーキを掛け続けると ESC が後退に入る
        if phase == 'brake' and t - t_brake > 0.4 and abs(slope(rows, t - 0.3, t)) < 0.1:
            phase = 'done'; t_stop = t; why = why if why != '時間切れ' else '止まった'
        if phase == 'done' and t - t_stop > 0.5: break
        send(thr, max(-0.3, min(0.3, -1.5 * yaw)))
finally:
    for _ in range(40): send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
stamp = time.strftime('%Y%m%d_%H%M%S')
with open(f'{S}/brake_cal_{stamp}.csv', 'w') as f:
    f.write('t,front,throttle,yaw,phase,odom_x,odom_y,odom_v\n'); f.writelines(f'{r[0]:.3f},{r[1]:.3f},{r[2]:+.2f},{r[3]:+.4f},{r[4]},{r[5]:.3f},{r[6]:.3f},{r[7]:+.3f}\n' for r in rows)
if t_brake is None:
    print(f'停止: {why}。ブレーキの位置まで届かなかった (正面 {st["front"]:.2f} m)'); raise SystemExit(1)
v_in = slope(rows, t_brake - 0.3, t_brake)                              # ブレーキ直前の実速度
f_brake = min(rows, key=lambda r: abs(r[0] - t_brake))[1]
t_end = t_stop if t_stop is not None else rows[-1][0]
dist = f_brake - st['front']; dur = t_end - 0.15 - t_brake              # 止まった判定の窓の半分を引く
decel = v_in * v_in / (2 * dist) if dist > 0.05 else float('nan')       # 距離からの平均の減速度
ib = min(range(len(rows)), key=lambda i: abs(rows[i][0] - t_brake)); rb = rows[ib]; re_ = rows[-1]
v_od = max(r[7] for r in rows[max(0, ib - 12):ib + 4]); d_od = math.hypot(re_[5] - rb[5], re_[6] - rb[6])
print(f'融合: ブレーキ前 {v_od:.2f} m/s、止まるまで {d_od:.2f} m、減速 {v_od * v_od / (2 * d_od) if d_od > 0.05 else float("nan"):.2f} m/s²、最高 {max(r[7] for r in rows):.2f} m/s')
print(f'停止: {why}。ブレーキ前 {v_in:.2f} m/s、止まるまで {dist:.2f} m・{dur:.2f} 秒、減速 {decel:.2f} m/s² (距離から) / '
      f'{v_in / dur if dur > 0.1 else float("nan"):.2f} (時間から)、正面 {st["front"]:.2f} m、向きのずれ {math.degrees(yaw):+.1f} 度')
new = not os.path.exists(f'{S}/brake_cal.csv')
with open(f'{S}/brake_cal.csv', 'a') as f:
    if new: f.write('time,throttle,brake,v_in,stop_dist,stop_time,decel,front0,front_end,why,v_odom,dist_odom\n')
    f.write(f'{stamp},{a.throttle},{a.brake},{v_in:.3f},{dist:.3f},{dur:.3f},{decel:.3f},{f0:.2f},{st["front"]:.2f},{why},{v_od:.3f},{d_od:.3f}\n')
