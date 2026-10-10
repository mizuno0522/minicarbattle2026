#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""スロットルと床の上の速度の関係を LiDAR だけで測る (RPM センサなしの較正、2026-10-10)。

一定のスロットルで直進し、正面の壁までの距離の減り方から速度を出す。車輪のパルスは使わない。
結果は arduino_bridge の見積もりの式 v = rpm_model_fwd_gain * (thr - rpm_model_fwd_offset) に合わせる
(hw_params.yaml。測った最大のスロットルまで rpm_model_max_throttle・rpm_model_v_max を上げられる)。

  throttle_speed_lidar.py --throttle 0.16            # 3 m 走って止まる
  throttle_speed_lidar.py --throttle 0.20 --dist 4
  throttle_speed_lidar.py --fit                      # これまでの記録から式を出すだけ (走らない)
  throttle_speed_lidar.py --throttle 0.16 --dry      # 走らずに、正面の距離と置き方だけ確かめる

置き方: 正面に壁が見える長い直線 (L1 のスタート位置から東向き)。低いスロットルから 1 段ずつ上げる。
必要なノード: arduino_bridge (hw.launch.py、★ rpm_model:=false。true だと 0.16 で頭打ちになる)・LiDAR (/scan)・
  IMU (/imu/yaw_rate)。cmd_arbiter (race.launch.py) は止めておく (/actuator_cmd を取り合う)。

安全: 進んだ距離 (--dist)・時間 (--max-time)・正面の残り (速度に応じて伸びる)・横の近さ・スキャンの途絶で止める。
  スロットルは --max-throttle (既定 0.30) まで。終了と Ctrl-C でニュートラル。
"""

import argparse
import csv
import math
import os
import sys
import time

import numpy as np

CSV = os.path.expanduser(os.environ.get(
    'THROTTLE_SPEED_CSV', '~/ros_ws/scratchpad/realcar_run/throttle_speed.csv'))
K_YAW, STEER_MAX = 1.5, 0.30          # 向きを保つ舵 (ジャイロの積分に比例)
SIDE_STOP = 0.15                      # 横がこれより近ければ止める [m]
COAST_DECEL = 1.5                     # 止まり方の見込み [m/s^2] (未実測なので控えめ。止まるまでの距離も記録する)
FRONT_MARGIN = 0.6                    # 止まった後に正面に残す距離 [m]


def fit(rows):
    """[(thr, v)] → (gain, offset)。2 点以上で最小二乗。"""
    t = np.array([r[0] for r in rows], dtype=float)
    v = np.array([r[1] for r in rows], dtype=float)
    k = v > 0.05
    if k.sum() < 2 or np.ptp(t[k]) < 1e-3:
        return None
    g, b = np.polyfit(t[k], v[k], 1)
    return float(g), float(-b / g)


def load_rows():
    if not os.path.exists(CSV):
        return []
    with open(CSV) as f:
        return [(float(r['throttle']), float(r['v_mps'])) for r in csv.DictReader(f) if r.get('ok') == '1']


def show_fit():
    rows = load_rows()
    for thr, v in sorted(rows):
        print(f'  スロットル {thr:.3f} → {v:.2f} m/s')
    r = fit(rows)
    if r is None:
        print('式を出すには、速度の出た記録が 2 段以上要ります。')
        return
    g, off = r
    tmax = max(t for t, _ in rows)
    vmax = max(v for _, v in rows)
    print(f'v = {g:.2f} * (thr - {off:.3f})   (いまの式: 10.00 * (thr - 0.075))')
    print('hw_params.yaml の arduino_bridge に書く値:')
    print(f'    rpm_model_fwd_gain: {g:.2f}\n    rpm_model_fwd_offset: {off:.3f}\n'
          f'    rpm_model_max_throttle: {tmax:.2f}\n    rpm_model_v_max: {vmax:.2f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--throttle', type=float)
    ap.add_argument('--dist', type=float, default=3.0, help='進む距離 [m]')
    ap.add_argument('--max-time', type=float, default=10.0)
    ap.add_argument('--max-throttle', type=float, default=0.30)
    ap.add_argument('--dry', action='store_true')
    ap.add_argument('--fit', action='store_true')
    a = ap.parse_args()
    if a.fit or a.throttle is None:
        show_fit()
        return
    if not 0.0 < a.throttle <= a.max_throttle:
        sys.exit(f'スロットルは 0〜{a.max_throttle} (上げるなら --max-throttle)')

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32
    from minicar_msgs.msg import DriveCommand

    rclpy.init()
    n = rclpy.create_node('throttle_speed_lidar')
    pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)
    st = dict(state='init', front=None, side=99.0, t_scan=0.0, yaw=0.0, t_gyro=None, bias=0.0,
              gyro_init=[], front_init=[], front0=None, t_go=None, t_stop=None, front_stop=None,
              why='', v_now=0.0, log=[], after=[])

    def send(thr, steer, brake=False):
        if a.dry:
            return
        m = DriveCommand()
        m.header.stamp = n.get_clock().now().to_msg()
        m.source = 'throttle_speed_lidar'
        m.use_raw_throttle = True
        m.throttle_norm = float(thr)
        m.steer_norm = float(steer)
        m.brake = bool(brake)
        pub.publish(m)

    def stop(why):
        if st['state'] in ('init', 'go'):
            st.update(state='stop', why=why, t_stop=time.monotonic(), front_stop=st['front'])

    def cb_gyro(m):
        now = time.monotonic()
        if st['state'] == 'init':
            st['gyro_init'].append(m.data)
        elif st['t_gyro'] is not None:
            st['yaw'] += (m.data - st['bias']) * min(0.1, now - st['t_gyro'])
        st['t_gyro'] = now

    def cb_scan(msg):
        now = time.monotonic()
        ang = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        r = np.asarray(msg.ranges, dtype=float)
        ok = np.isfinite(r) & (r > 0.05) & (r < msg.range_max * 0.99) & (np.abs(ang) < math.radians(95))
        x, y = (r * np.cos(ang))[ok], (r * np.sin(ang))[ok]
        f = (np.abs(y) < 0.12) & (x > 0.15)
        st['front'] = float(np.percentile(x[f], 20)) if f.sum() >= 3 else None
        s = (x > -0.10) & (x < 0.30)
        st['side'] = float(np.abs(y[s]).min()) if s.any() else 99.0
        st['t_scan'] = now
        if st['front'] is None:
            return
        if st['state'] == 'init':
            st['front_init'].append(st['front'])
        elif st['state'] == 'go':
            st['log'].append((now - st['t_go'], st['front']))
            if len(st['log']) >= 8:                      # 直近 8 スキャンの傾き = いまの速度
                t, d = np.array(st['log'][-8:]).T
                st['v_now'] = max(0.0, float(-np.polyfit(t, d, 1)[0]))
        elif st['state'] == 'stop':
            st['after'].append((now - st['t_stop'], st['front']))

    def tick():
        now = time.monotonic()
        s = st['state']
        if s == 'init':
            send(0.0, 0.0, True)
            if len(st['front_init']) >= 20 and len(st['gyro_init']) >= 20:
                st['bias'] = float(np.median(st['gyro_init']))
                st['front0'] = float(np.median(st['front_init']))
                sp = float(np.ptp(st['front_init']))
                v_exp = max(0.3, 10.0 * (a.throttle - 0.075) * 1.5)       # 見込みより 5 割速くても止まれる余裕で判定
                need = a.dist + v_exp ** 2 / (2 * COAST_DECEL) + FRONT_MARGIN
                print(f'正面 {st["front0"]:.2f} m (ばらつき {sp*100:.0f} cm)、横 {st["side"]:.2f} m、'
                      f'ジャイロの偏り {math.degrees(st["bias"]):+.2f} 度/秒、要る直線 {need:.2f} m', flush=True)
                if st['front0'] < need:
                    stop(f'正面が足りない ({st["front0"]:.2f} < {need:.2f} m)。--dist を短くするか置き直す')
                elif sp > 0.10:
                    stop('正面の距離が安定しない')
                elif a.dry:
                    stop('dry')
                else:
                    st.update(state='go', t_go=now, yaw=0.0)
            elif now - t_start > 5.0:
                stop('/scan か /imu/yaw_rate が来ない')
            return
        if s == 'go':
            prog = st['front0'] - st['front'] if st['front'] is not None else 0.0
            v = st['v_now']
            if now - st['t_scan'] > 0.3:
                stop('スキャンが途絶えた')
            elif prog >= a.dist:
                stop('距離に達した')
            elif st['front'] is not None and st['front'] < FRONT_MARGIN + v * v / (2 * COAST_DECEL) + 0.15 * v:
                stop(f'正面の残りが足りない ({st["front"]:.2f} m、{v:.2f} m/s)')
            elif st['side'] < SIDE_STOP:
                stop(f'横が近い ({st["side"]:.2f} m)')
            elif now - st['t_go'] > a.max_time:
                stop('時間切れ')
            else:
                send(a.throttle, max(-STEER_MAX, min(STEER_MAX, -K_YAW * st['yaw'])))
                return
        send(0.0, 0.0, True)

    n.create_subscription(LaserScan, '/scan', cb_scan, qos_profile_sensor_data)
    n.create_subscription(Float32, '/imu/yaw_rate', cb_gyro, 20)
    n.create_timer(0.05, tick)
    t_start = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            if st['state'] == 'stop' and time.monotonic() - st['t_stop'] > (0.2 if not st['log'] else 2.5):
                break
    except KeyboardInterrupt:
        stop('Ctrl-C')
    finally:
        for _ in range(10):
            send(0.0, 0.0, True)
            rclpy.spin_once(n, timeout_sec=0.02)

    print(f'停止: {st["why"]}')
    log = np.array(st['log']) if st['log'] else np.zeros((0, 2))
    if len(log) < 20:
        return
    t, d = log.T
    prog = st['front0'] - d
    # 定常の速度: 進んだ距離の後ろ半分の傾き。そこで速度が伸び続けていたら (前半/後半で 1 割以上違う) 定常に達していない
    k = prog > 0.5 * prog.max()
    v = float(-np.polyfit(t[k], d[k], 1)[0])
    h = k & (prog > 0.75 * prog.max())
    v_late = float(-np.polyfit(t[h], d[h], 1)[0]) if h.sum() >= 5 else v
    steady = abs(v_late - v) < 0.10 * max(v, 0.1)
    coast = None
    if st['after'] and st['front_stop'] is not None:
        coast = st['front_stop'] - float(np.median([x[1] for x in st['after'][-5:]]))
    ok = v > 0.05 and steady and st['why'] in ('距離に達した',) or (v > 0.05 and steady and st['why'].startswith('正面の残り'))
    print(f'スロットル {a.throttle:.3f}: 速度 {v:.2f} m/s (終盤 {v_late:.2f})、{prog.max():.2f} m を {t[-1]:.1f} 秒、'
          f'向きのずれ {math.degrees(st["yaw"]):+.1f} 度'
          + (f'、止まるまで {coast:.2f} m' if coast is not None else '')
          + ('' if steady else '  ★ 速度が伸び続けている (--dist を長く)')
          + ('' if ok else '  → 記録は式に使わない'))
    new = not os.path.exists(CSV)
    os.makedirs(os.path.dirname(CSV), exist_ok=True)
    with open(CSV, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['time', 'throttle', 'v_mps', 'v_late', 'dist_m', 'coast_m', 'why', 'ok'])
        w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), a.throttle, round(v, 3), round(v_late, 3),
                    round(float(prog.max()), 2), '' if coast is None else round(coast, 2), st['why'], int(bool(ok))])
    show_fit()


if __name__ == '__main__':
    main()
