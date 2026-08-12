#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
1 試行ぶんの走行を評価して JSON に書き出す (自動チューニングの評価器)。

  python3 eval_run.py --laps 2 --timeout 90 --out /tmp/trial.json

測定は「一定時間で何周したか」ではなく **「規定周回のタイム」** で行う。
時間打ち切りだと、計測終了時に車がコースのどこにいるかで端数がばらつき、
そのばらつきがそのままスコアのノイズになる (実測 σ≈3.0点)。
距離を固定すれば、測っているのは純粋に「速さ」と「正確さ」になる。

発進直後は加速とスタック誤検出でばらつくので warmup_s だけ捨てる。

指標:
  time_s        規定周回に要した時間 [s]  ← 速さの主指標
  lap_time_s    1 周あたり [s]
  completed     規定周回に到達したか (false ならタイムアウト)
  laps          周回数 (端数込み。進んだ距離をコース長で割る)
  ref_err_mean  参照ライン (大域ルート) からの横誤差 [m]  ← 精度の主指標
  ref_err_max   同 最大
  contacts      壁への接近 (最寄り壁 < 0.06m) を数えたイベント数
  stucks        スタック検出の回数
  plan_valid    経路計画が使えていた割合
  speed_mean    平均速度 [m/s]
"""
import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry

sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from course import default_course, surface_at

from minicar_msgs.msg import PlanStatus


class Eval(Node):

    def __init__(self, target_laps, warmup):
        super().__init__('eval_run')
        self.target_laps = target_laps
        self.warmup = warmup
        self.t_start = None      # warmup 後の計測開始時刻
        self.finished_t = None
        self.course = default_course(True)
        self.t0 = None
        self.dist = 0.0
        self.prev = None
        self.ref_err = []
        self.contacts = 0
        self.in_contact = False
        self.stucks = 0
        self.prev_stuck = False
        self.plan_ok = 0
        self.plan_n = 0
        self.speeds = []
        # タイヤ (左右) がどの路面に乗ったか。乗り上げの検出に使う
        self.n_pose = 0
        self.on_mu_low = 0
        self.on_rough = 0
        self.straddle = 0
        self.half_track = 0.11
        self.mu_spots = []
        self.rough_spots = []
        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        self.create_subscription(PlanStatus, '/route/status', self.cb_route, 20)
        self.create_subscription(PlanStatus, '/plan/status', self.cb_plan, 20)
        self.create_subscription(Bool, '/behavior/stuck', self.cb_stuck, 10)

    def cb_odom(self, m):
        now = time.monotonic()
        if self.t0 is None:
            self.t0 = now
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        # 発進直後 (warmup) は計測に入れない
        if now - self.t0 < self.warmup:
            self.prev = (x, y)
            return
        if self.t_start is None:
            self.t_start = now
        if self.prev is not None:
            self.dist += math.hypot(x - self.prev[0], y - self.prev[1])
        self.prev = (x, y)
        if (self.finished_t is None
                and self.dist >= self.target_laps * self.course.total_length):
            self.finished_t = now
        self.speeds.append(abs(m.twist.twist.linear.x))
        # 左右輪の位置での路面を見る (車体半幅 0.11m)
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        nx, ny = -math.sin(yaw), math.cos(yaw)
        sl = surface_at(x + nx * self.half_track, y + ny * self.half_track)
        sr = surface_at(x - nx * self.half_track, y - ny * self.half_track)
        self.n_pose += 1
        if 'MU_LOW' in (sl, sr):
            self.on_mu_low += 1
            self.mu_spots.append((round(x, 2), round(y, 2)))
        if 'ROUGH' in (sl, sr):
            self.on_rough += 1
            self.rough_spots.append((round(x, 2), round(y, 2)))
        if sl != sr and ('MU_LOW' in (sl, sr) or 'ROUGH' in (sl, sr)):
            self.straddle += 1          # 左右で路面が違う = スピンしやすい

        clr = self.course.clearance(x, y)
        if clr < 0.06 and not self.in_contact:
            self.contacts += 1
            self.in_contact = True
        elif clr > 0.10:
            self.in_contact = False

    def cb_route(self, m):
        if m.valid:
            self.ref_err.append(abs(m.lateral_offset_m))

    def cb_plan(self, m):
        self.plan_n += 1
        self.plan_ok += 1 if m.valid else 0

    def cb_stuck(self, m):
        if m.data and not self.prev_stuck:
            self.stucks += 1
        self.prev_stuck = bool(m.data)

    def result(self):
        e = np.array(self.ref_err) if self.ref_err else np.array([1.0])
        v = np.array(self.speeds) if self.speeds else np.array([0.0])
        t_used = ((self.finished_t or time.monotonic())
                  - (self.t_start or time.monotonic()))
        laps = self.dist / self.course.total_length
        return dict(
            completed=bool(self.finished_t is not None),
            time_s=round(t_used, 2),
            lap_time_s=round(t_used / max(0.01, laps), 2),
            laps=round(laps, 3),
            dist_m=round(self.dist, 2),
            ref_err_mean=round(float(e.mean()), 4),
            ref_err_max=round(float(e.max()), 4),
            contacts=self.contacts,
            stucks=self.stucks,
            plan_valid=round(self.plan_ok / max(1, self.plan_n), 3),
            speed_mean=round(float(v.mean()), 3),
            on_mu_low=round(self.on_mu_low / max(1, self.n_pose), 4),
            on_rough=round(self.on_rough / max(1, self.n_pose), 4),
            straddle=round(self.straddle / max(1, self.n_pose), 4),
            mu_spots=self.mu_spots[:40],
            rough_spots=self.rough_spots[:40],
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--laps', type=float, default=2.0)
    ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--warmup', type=float, default=4.0)
    ap.add_argument('--out', default='/tmp/trial.json')
    a = ap.parse_args()
    rclpy.init()
    n = Eval(a.laps, a.warmup)
    t_end = time.monotonic() + a.timeout
    while rclpy.ok() and time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.finished_t is not None:      # 規定周回に達したら即終了
            break
    res = n.result()
    with open(a.out, 'w') as f:
        json.dump(res, f)
    print(json.dumps(res, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
