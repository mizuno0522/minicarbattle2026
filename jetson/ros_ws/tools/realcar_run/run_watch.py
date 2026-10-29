#!/usr/bin/env python3
"""発進 (/odom/reset → 0.5 s → /run true) して記録するだけの監視役。スタックの復帰には割り込まない。
止めるのは: 時間切れ / 融合の位置が地図の外に 8 秒 / Ctrl-C・SIGTERM。止めるときは /run false。
usage: run_watch.py <秒>            すぐ発進、時間切れまで
       run_watch.py <秒> --armed    常駐。GO ファイル (同じ場所の go) が出来たら即発進し、1 周してスタート付近で停止 → また待つ"""
import sys, os, time, math, signal
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from minicar_msgs.msg import FusionState, VehicleStatus

ARMED = '--armed' in sys.argv; args = [a for a in sys.argv[1:] if not a.startswith('--')]
DUR = float(args[0]) if args else 60.0
GO = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'go')
HALF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'half')
QUAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'qualify')   # あれば予選の形 (3 周、race_manager が終わらせる)
rclpy.init(); n = rclpy.create_node('run_watch')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub_run = n.create_publisher(Bool, '/run', 10)
pub_reset = n.create_publisher(Bool, '/odom/reset', latched)
st = dict(x=float('nan'), y=float('nan'), v=0.0, front=float('nan'), ctrl='?', wheel=0.0, health=float('nan'), dist=0.0)
def cb_odom(m):
    st['x'], st['y'], st['v'] = m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x
def cb_scan(m):
    r = np.asarray(m.ranges, float); a = m.angle_min + np.arange(r.size) * m.angle_increment
    k = np.isfinite(r) & (r > 0.03) & (np.abs(a) < math.radians(12))
    st['front'] = float(np.min(r[k])) if np.any(k) else 9.9
n.create_subscription(Odometry, '/fusion/odom', cb_odom, 10)
n.create_subscription(LaserScan, '/scan', cb_scan, qos_profile_sensor_data)
n.create_subscription(String, '/active_controller', lambda m: st.update(ctrl=m.data), 10)
n.create_subscription(VehicleStatus, '/vehicle_status', lambda m: st.update(wheel=m.wheel_speed_mps), 10)
n.create_subscription(FusionState, '/fusion/state', lambda m: st.update(health=m.data_health), 10)
from std_msgs.msg import Float32 as _F32, Int32 as _I32
laps = []
n.create_subscription(_F32, '/last_lap_time', lambda m: (laps.append(m.data), print(f'  ★ LAP {len(laps)}: {m.data:.2f} 秒', flush=True)) if m.data > 1.0 and (not laps or abs(laps[-1] - m.data) > 1e-3) else None, 10)
# 発進直後に舵の指令と逆へ曲がったら止める (2026-10-12: サーボのケーブルが抜けて右へ切れたまま発進し 1.5 秒で壁)
from minicar_msgs.msg import DriveCommand as _DC
n.create_subscription(_DC, '/actuator_cmd', lambda m: st.update(steer=m.steer_norm), 10)
n.create_subscription(_F32, '/imu/yaw_rate', lambda m: st.update(wz=m.data), 20)
st.update(steer=0.0, wz=0.0)
stop = {'why': None}
signal.signal(signal.SIGTERM, lambda *a: stop.update(why='SIGTERM'))
def spin(sec):
    t = time.monotonic()
    while time.monotonic() - t < sec: rclpy.spin_once(n, timeout_sec=0.02)
def run_once():
    stop['why'] = None; laps.clear()
    pub_reset.publish(Bool(data=True)); spin(0.5)
    for _ in range(3): pub_run.publish(Bool(data=True)); spin(0.1)
    x0 = st['x']
    print(f'発進 ({DUR:.0f} 秒)。開始位置 ({st["x"]:.2f}, {st["y"]:.2f})', flush=True)
    t0 = time.monotonic(); t_out = None; fr_hist = []; t_wrong = 0.0; t_log = 0.0; px = py = None; st['dist'] = 0.0
    try:
        while stop['why'] is None:
            spin(0.1); t = time.monotonic() - t0
            if px is not None and math.isfinite(st['x']):
                step = math.hypot(st['x'] - px, st['y'] - py); st['dist'] += step
                # 0.1 秒で 1 m 超は再位置決めの飛び。衝突の後に位置を失ったまま走り続けた (2026-10-11) ので止める
                # 2026-10-12: 1.0 → 2.0 m。壁沿いの 0.7〜1.2 m の位置の修正 (適合度 0.8 以上、スタック側が 0.5 秒止まって続ける) で 2 本打ち切っていた
                if step > 2.0: stop['why'] = f'融合の位置が {step:.1f} m 飛んだ'
            px, py = st['x'], st['y']
            outside = not (-0.5 < st['x'] < 12.5 and -0.5 < st['y'] < 8.5)
            t_out = (t_out or t) if outside else None
            # 止まっているのに駆動している (2026-10-12: 芝の上でモータが止まったまま 6 秒駆動し続け、位置の推定だけ進んだ)。
            # 正面の距離が 4 秒 ±3 cm で変わらず、見積もりの車輪速が出ていたら止める
            fr_hist.append((t, st['front'])); fr_hist[:] = [q for q in fr_hist if t - q[0] <= 4.0]   # 4 秒: 動き出しの上乗せと BT の後退が先に働けるように
            stalled = (t > 3.0 and len(fr_hist) >= 30 and t - fr_hist[0][0] > 3.8 and st['front'] < 20.0
                       and max(q[1] for q in fr_hist) - min(q[1] for q in fr_hist) < 0.03 and st['wheel'] > 0.5)
            if t - t_log >= 2.0:
                t_log = t
                print(f'{t:5.1f}s ({st["x"]:5.2f},{st["y"]:5.2f}) v {st["v"]:+.2f} 見積もり車輪 {st["wheel"]:+.2f} 前 {st["front"]:.2f} m {st["ctrl"]} 健全 {st["health"]:.2f}', flush=True)
            if t < 3.0:
                wrong = (abs(st['wz']) > 0.6 and ((abs(st['steer']) > 0.3 and st['wz'] * st['steer'] < 0) or (abs(st['steer']) < 0.1 and abs(st['wz']) > 0.8)))
                t_wrong = (t_wrong + 0.1) if wrong else 0.0
            if stalled: stop['why'] = f'★ 止まっているのに駆動している (正面 {st["front"]:.2f} m のまま、見積もり {st["wheel"]:.1f} m/s)。モータのストールか ESC'
            elif t < 3.0 and t_wrong >= 0.25: stop['why'] = f'舵の指令 {st["steer"]:+.2f} と逆へ曲がっている (ヨーレート {math.degrees(st["wz"]):+.0f} 度/s)'
            elif 2.5 < t < 4.0 and st['dist'] < 0.15: stop['why'] = f'★ 発進しない (2.5 秒で {st["dist"]:.2f} m、制御 {st["ctrl"] or "なし"})。もう一度 start.sh'
            elif t > DUR: stop['why'] = '時間切れ'
            elif t_out is not None and t - t_out > 1.5: stop['why'] = '融合の位置が地図の外に 1.5 秒'
            # 1 周してスタートの手前 0.6 m (惰行ぶん) まで戻ったら止める
            elif ARMED and os.path.exists(GO + '.stop'): os.remove(GO + '.stop'); stop['why'] = '停止ファイル'
            elif ARMED and os.path.exists(QUAL):
                # 予選: 3 周を数え終えたら (race_manager も終了を出す) すぐ止める。ブレーキは cmd_arbiter の halt_brake
                if len(laps) >= 3: stop['why'] = f'予選 3 周 合計 {sum(laps[:3]):.2f} 秒 (LAP ' + ' / '.join(f'{x:.2f}' for x in laps[:3]) + ')'
            elif ARMED and t > 12.0 and x0 - 0.6 < st['x'] < x0 + 1.0 and st['y'] < 1.8: stop['why'] = '1 周 (スタート付近)'
            # 南半分だけの試走: half ファイル (中身は x [m]) があれば、東の折り返しを抜けて L2 を西へ x まで来た所で止める
            elif ARMED and t > 3.0 and os.path.exists(HALF) and st['y'] > 1.9 and st['x'] < float(open(HALF).read().strip() or 6.5): stop['why'] = '南半分 (L2) で停止'
            elif ARMED and os.path.exists(GO + '.stop'): os.remove(GO + '.stop'); stop['why'] = '停止ファイル'
    except KeyboardInterrupt:
        stop['why'] = '中断'
    for _ in range(5): pub_run.publish(Bool(data=False)); spin(0.1)
    print(f'停止: {stop["why"]}。{time.monotonic()-t0:.0f} 秒、融合の移動 {st["dist"]:.1f} m、最後 ({st["x"]:.2f},{st["y"]:.2f}) 前 {st["front"]:.2f} m', flush=True)

spin(1.0)
if not ARMED:
    run_once()
else:
    for f in (GO, GO + '.stop'):
        if os.path.exists(f): os.remove(f)
    print('待機 (go ファイルで発進)', flush=True)
    while stop['why'] not in ('SIGTERM', '中断'):
        spin(0.05)
        if os.path.exists(GO):
            os.remove(GO); run_once()
            # 走行中に作られた go (二重の go.sh) で、止めた直後に置き直しなしで再発進しない (2026-10-29)
            if os.path.exists(GO): os.remove(GO); print('走行中の go は捨てた', flush=True)
            if stop['why'] in ('SIGTERM', '中断'): break
            print('待機 (go ファイルで発進)', flush=True)
