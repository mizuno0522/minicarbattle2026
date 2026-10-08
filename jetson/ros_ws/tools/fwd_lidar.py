#!/usr/bin/env python3
"""LiDAR で距離を測りながら直進して止まる (通路内、右壁に平行を保つ)。

usage: fwd_lidar.py <distance_m> [--dry]   (負の距離 = 後退、後方は超音波でガード)
"""
import collections
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand, VehicleStatus

DIR = 1.0 if float(sys.argv[1]) >= 0 else -1.0
GOAL = abs(float(sys.argv[1]))
DRY = '--dry' in sys.argv
THR_CRUISE, THR_SLOW = 0.12, 0.10
K_PSI, K_Y, STEER_MAX = 1.2, 1.5, 0.30
FRONT_STOP, SIDE_STOP, REAR_STOP = 0.32, 0.17, 0.30
TIMEOUT = 180.0
# 後退は ESC の出力が弱く 0.12 では床で動かない (10/7)。速度を見てスロットルを探す。
REV_V_TARGET, REV_THR_MAX, REV_KI = 0.30, 0.55, 0.15
REV_THR_START = 0.22      # 床で動き出す値 (10/7)
# 段差を助走で越えるときの上書き (環境変数)
import os
REV_V_TARGET = float(os.environ.get('REV_V', REV_V_TARGET))
REV_THR_START = float(os.environ.get('REV_START', REV_THR_START))
REV_THR_MAX = float(os.environ.get('REV_MAX', REV_THR_MAX))
# 段差で車体が傾くと奥の壁も側壁も一時的に外れる。この scan 数までは走り続ける。
LOST_MAX = 60


class Fwd:
    def __init__(self):
        self.n = rclpy.create_node('fwd_run')
        self.pub = self.n.create_publisher(DriveCommand, '/actuator_cmd', 10)
        self.n.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data)
        self.n.create_subscription(Float32, '/sensors/wheel_distance', self.cb_wheel, 10)
        self.n.create_subscription(VehicleStatus, '/vehicle_status', self.cb_status, 10)
        self.n.create_subscription(Range, '/sensors/sonar_rear', self.cb_rear, qos_profile_sensor_data)
        self.n.create_timer(0.05, self.tick)
        self.rear = 99.0
        self.rear_low = 0
        self.re_n = 0
        self.stall_t = None
        self.vw = 0.0
        self.wheel_hist = collections.deque(maxlen=16)
        self.wall = None            # (m, c) 右壁の直線 y = m x + c
        self.c0 = None
        self.far0 = None
        self.far_hist = collections.deque(maxlen=5)
        self.init_far = []
        self.prog_hist = collections.deque(maxlen=40)
        self.progress = 0.0
        self.v = 0.0
        self.steer = 0.0
        self.thr = 0.0
        self.state = 'init'
        self.reason = ''
        self.t_scan = 0.0
        self.t_go = None
        self.t_stop = None
        self.bad = 0
        self.wheel_sum = 0.0
        self.wheel_n = 0
        self.status = None
        self.log = []
        self.final = []

    def cb_wheel(self, m):
        if self.state == 'go':
            self.wheel_sum += m.data
            self.wheel_n += 1 if m.data != 0.0 else 0

    def cb_rear(self, m):
        self.rear = m.range
        ok = m.min_range < m.range < REAR_STOP
        self.rear_low = self.rear_low + 1 if ok else 0

    def cb_status(self, m):
        self.status = m

    def send(self, thr, steer):
        if DRY:
            return
        m = DriveCommand()
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.source = 'fwd_run'
        m.use_raw_throttle = True
        m.throttle_norm = float(DIR * thr)
        m.steer_norm = float(steer)
        m.brake = thr == 0.0
        self.pub.publish(m)

    def stop(self, why):
        if self.state in ('init', 'go'):
            self.state = 'stop'
            self.reason = why
            self.t_stop = time.monotonic()
        self.thr = 0.0

    def fit_wall(self, x, y):
        if self.wall is None:
            s = (x > -0.4) & (x < 2.5) & (y > -0.60) & (y < -0.25)
        else:
            m, c = self.wall
            s = (x > -0.4) & (x < 2.5) & (np.abs(y - (m * x + c)) < 0.10)
        if s.sum() < 15:
            return False
        m, c = np.polyfit(x[s], y[s], 1)
        res = np.abs(y[s] - (m * x[s] + c))
        k = res < 0.03
        if k.sum() < 12:
            return False
        m, c = np.polyfit(x[s][k], y[s][k], 1)
        if abs(m) > 0.5:
            return False
        self.wall = (float(m), float(c))
        return True

    def cb_scan(self, msg):
        now = time.monotonic()
        a = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        r = np.asarray(msg.ranges, dtype=float)
        ok = np.isfinite(r) & (r > 0.05) & (np.abs(a) < math.radians(100))
        x = (r * np.cos(a))[ok]
        y = (r * np.sin(a))[ok]
        self.t_scan = now

        good = self.fit_wall(x, y)
        self.bad = 0 if good else self.bad + 1
        if self.wall is None:
            return
        m, c = self.wall
        th = math.atan(m)                       # 正 = 車が壁に対して右を向いている
        # 通路座標 (右壁に平行) へ回す。yw = 右壁からの距離。
        ct, st = math.cos(th), math.sin(th)
        xr = ct * x + st * y
        yr = -st * x + ct * y
        yw = yr - c * ct
        if self.c0 is None:
            self.c0 = c * ct
        # 奥の壁: 発進時の車体中心より左 0.03〜0.30m の帯で最も遠い面
        lo = -self.c0 + 0.03
        s = (yw > lo) & (yw < lo + 0.27) & (xr > 1.0)
        far = None
        if s.sum() >= 4:
            xs = xr[s]
            far = float(np.median(xs[xs > xs.max() - 0.25]))

        # ガード (車体座標)
        f = (np.abs(y) < 0.14) & (x > 0.08)
        front = float(x[f].min()) if f.any() else 99.0
        sd = (x > -0.15) & (x < (0.25 if DIR > 0 else 0.10))   # 後退中は前方の物体を側方に数えない
        side = float(np.abs(y[sd]).min()) if sd.any() else 99.0

        if self.state == 'init':
            if far is not None and good:
                self.init_far.append(far)
            if len(self.init_far) >= 20:
                self.far0 = float(np.median(self.init_far))
                sp = float(np.percentile(self.init_far, 90) - np.percentile(self.init_far, 10))
                print(f'init: far0={self.far0:.3f}m (spread {sp*1000:.0f}mm) wall c={c:.3f} '
                      f'th={math.degrees(th):.1f}deg front={front:.2f} side={side:.2f}', flush=True)
                if DIR > 0 and self.far0 - GOAL < 0.5:
                    self.stop(f'奥の壁まで {self.far0:.2f}m しかない')
                elif sp > 0.08:
                    self.stop('奥の壁の測距が安定しない')
                elif DRY:
                    self.stop('dry')
                else:
                    self.state = 'go'
                    self.t_go = now
            return

        if far is not None:
            p = DIR * (self.far0 - far)
            # 見失っているあいだに進んだ分は、連続 5 scan そろった値で取り直す
            self.re_n = self.re_n + 1 if abs(p - getattr(self, 'p_raw', p)) < 0.05 else 0
            self.p_raw = p
            if abs(p - self.progress) < 0.30:
                self.far_hist.append(p)
                self.progress = float(np.median(self.far_hist))
                self.far_bad = 0
            elif self.re_n >= 5 and abs(p - self.progress) < 1.0:
                self.far_hist.clear()
                self.far_hist.append(p)
                self.progress = p
                self.far_bad = 0
            else:
                self.far_bad = getattr(self, 'far_bad', 0) + 1
        else:
            self.far_bad = getattr(self, 'far_bad', 0) + 1

        if self.state == 'go':
            t = now - self.t_go
            self.prog_hist.append((now, self.progress))
            self.wheel_hist.append((now, abs(self.wheel_sum)))
            if len(self.prog_hist) >= 10:
                (t0, p0), (t1, p1) = self.prog_hist[-16 if len(self.prog_hist) >= 16 else 0], self.prog_hist[-1]
                self.v = (p1 - p0) / max(t1 - t0, 1e-3)
                (t0, w0), (t1, w1) = self.wheel_hist[0], self.wheel_hist[-1]
                self.vw = (w1 - w0) / max(t1 - t0, 1e-3)
            dy = c * ct - self.c0
            if DIR > 0:
                raw = K_PSI * th + K_Y * dy
            else:
                # 後退: 舵の効きが逆。横ずれは「鼻を寄った側へ向けて下がる」で戻す。
                raw = -K_PSI * (th - max(-0.1, min(0.1, 1.0 * dy)))
            raw = max(-STEER_MAX, min(STEER_MAX, raw))
            self.steer += 0.3 * (raw - self.steer)
            if DIR > 0:
                self.thr = THR_SLOW if (GOAL - self.progress < 0.5 or self.v > 0.6) else THR_CRUISE
            else:
                vt = 0.10 if GOAL - self.progress < 0.5 else REV_V_TARGET
                e = vt - max(self.v, self.vw)
                self.rev_thr = getattr(self, 'rev_thr', REV_THR_START) + REV_KI * (e if e > 0 else 3 * e) * 0.025
                self.rev_thr = max(THR_SLOW, min(REV_THR_MAX, self.rev_thr))
                self.thr = THR_SLOW if max(self.v, self.vw) > 0.6 else self.rev_thr

            # モータを止めたまま押し続けない
            if t < 4.0 or abs(self.v) > 0.03 or (DIR < 0 and self.thr < REV_THR_MAX - 0.005):
                self.stall_t = None
            elif self.stall_t is None:
                self.stall_t = now
            if self.progress >= GOAL - 0.03:
                self.stop('goal')
            elif DIR > 0 and front < FRONT_STOP:
                self.stop(f'前方 {front:.2f}m に物体')
            elif DIR < 0 and self.rear_low >= 3:
                self.stop(f'後方 {self.rear:.2f}m に物体 (超音波)')
            elif side < SIDE_STOP:
                self.stop(f'側方 {side:.2f}m')
            elif self.bad > LOST_MAX:
                self.stop('右壁を見失った')
            elif self.far_bad > LOST_MAX:
                self.stop('奥の壁を見失った')
            elif self.v > 1.0:
                self.stop(f'速すぎる {self.v:.2f}m/s')
            elif t > 14.0 and self.progress < 0.05:
                self.stop(f'14秒たっても動かない (thr {self.thr:.2f})')
            elif self.stall_t is not None and now - self.stall_t > 3.0:
                self.stop(f'3秒進まない (thr {self.thr:.2f}、段差か壁)')
            elif t > TIMEOUT:
                self.stop('timeout')
            self.send(self.thr, self.steer if self.thr else 0.0)
            self.log.append((t, self.progress, self.v, self.thr, self.steer,
                             math.degrees(th), c * ct - self.c0, front, side, self.wheel_sum))
            if len(self.log) % 80 == 0:
                print(f't={t:5.1f} prog={self.progress:5.2f} v={self.v:4.2f} thr={self.thr:.2f} '
                      f'steer={self.steer:+.2f} th={math.degrees(th):+.1f} '
                      f'vw={self.vw:4.2f} dy={c*ct-self.c0:+.3f} front={front:.2f} side={side:.2f} rear={self.rear:.2f}', flush=True)
        elif self.state == 'stop':
            self.send(0.0, 0.0)
            if now - self.t_stop > 1.5 and far is not None:
                self.final.append((DIR * (self.far0 - far) if self.far0 else 0.0, front, side,
                                   math.degrees(th), c * ct - (self.c0 or 0.0)))

    def tick(self):
        now = time.monotonic()
        if self.state == 'go' and now - self.t_scan > 0.3:
            self.stop('scan が途切れた')
        if self.state == 'stop':
            self.send(0.0, 0.0)


def main():
    rclpy.init()
    f = Fwd()
    t0 = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(f.n, timeout_sec=0.05)
            if f.state == 'init' and time.monotonic() - t0 > 10:
                f.stop('初期化できない (scan / 壁 / 奥の壁)')
                f.t_stop = time.monotonic() - 3.5
            if f.state == 'stop' and (len(f.final) >= 20 or time.monotonic() - f.t_stop > 4.0):
                break
    finally:
        for _ in range(10):
            f.send(0.0, 0.0)
            rclpy.spin_once(f.n, timeout_sec=0.02)
    print(f'STOP: {f.reason}')
    if f.log:
        print(f'  判定時 progress={f.log[-1][1]:.3f}m t={f.log[-1][0]:.1f}s')
        v = np.array([l[2] for l in f.log])
        print(f'  速度 平均={f.log[-1][1]/max(f.log[-1][0],1e-3):.2f} 最大={v.max():.2f} m/s')
        print(f'  車輪換算 sum={f.wheel_sum:.3f}m (非ゼロ {f.wheel_n} 回)')
        np.savetxt(sys.path[0] + '/fwd_log.csv', np.array(f.log), fmt='%.4f', delimiter=',',
                   header='t,progress,v,thr,steer,th_deg,dy,front,side,wheel_sum')
    if f.final:
        fin = np.median(np.array(f.final), axis=0)
        print(f'  停止後 progress={fin[0]:.3f}m front={fin[1]:.2f} side={fin[2]:.2f} '
              f'th={fin[3]:+.1f}deg dy={fin[4]:+.3f}m')
    if f.status is not None:
        s = f.status
        print(f'  status armed={s.armed} failsafe={s.failsafe} link={s.link_hz:.0f}Hz')
    f.n.destroy_node()
    rclpy.shutdown()


main()
