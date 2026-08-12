#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
「カメラを使う構成が使わない構成より 1 周 50% 遅い」原因を切り分ける計測。

  python3 camera_cost.py --seconds 70 --tag full

同時に 3 つの見方で記録する:
  1. どこで遅いのか  … 区間(ZoneState)別・行動(behavior/state)別の平均速度と滞在割合
  2. 指令が遅いのか、出せていないのか … /actuator_cmd の目標速度 vs /odom の実速度
  3. 計算が間に合っていないのか … 各ノードの CPU、シムの遅れ警告、各トピックの実レート

出力は JSON (--out)。カメラ有無の 2 本を取って比べる。
"""

import argparse
import collections
import json
import math
import re
import subprocess
import time

import psutil
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import String, Int32
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from minicar_msgs.msg import ZoneState, DriveCommand, LaneInfo

ZONE = {0: 'UNKNOWN', 1: '通常路', 2: '①トンネル', 3: '②坂道', 4: '③ライト',
        5: '④低/高μ', 6: '⑤狭い道', 7: '⑥矢印ゲート', 8: '⑦でこぼこ',
        9: '⑧駐車'}


class Probe(Node):

    def __init__(self):
        super().__init__('camera_cost_probe')
        self.zone = 0
        self.state = '-'
        self.t_prev = None
        self.speed = 0.0
        self.zone_t = collections.defaultdict(float)
        self.zone_v = collections.defaultdict(float)
        self.state_t = collections.defaultdict(float)
        self.state_v = collections.defaultdict(float)
        self.cmd_speed = []
        self.speeds = []
        self.lane_valid = 0
        self.lane_n = 0
        self.counts = collections.Counter()
        self.dist = 0.0
        self.prev_xy = None
        self.lap = 0

        best = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                          history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_subscription(String, '/behavior/state', self.cb_state, 10)
        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_cmd, 20)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(Int32, '/lap_count', self.cb_lap, 10)
        for topic, typ in (('/camera/image_raw', Image), ('/scan', LaserScan)):
            self.create_subscription(
                typ, topic, lambda m, t=topic: self.counts.update([t]), best)

    def cb_lap(self, m):
        self.lap = m.data

    def cb_zone(self, m):
        self.zone = m.zone

    def cb_state(self, m):
        self.state = m.data or '-'

    def cb_lane(self, m):
        self.lane_n += 1
        self.lane_valid += 1 if m.valid else 0

    def cb_cmd(self, m):
        self.cmd_speed.append(abs(m.speed_mps))

    def cb_odom(self, m):
        now = time.monotonic()
        v = abs(m.twist.twist.linear.x)
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        if self.prev_xy is not None:
            self.dist += math.hypot(x - self.prev_xy[0], y - self.prev_xy[1])
        self.prev_xy = (x, y)
        if self.t_prev is not None:
            dt = now - self.t_prev
            if dt < 0.5:
                z = ZONE.get(self.zone, str(self.zone))
                self.zone_t[z] += dt
                self.zone_v[z] += v * dt
                self.state_t[self.state] += dt
                self.state_v[self.state] += v * dt
        self.t_prev = now
        self.speeds.append(v)
        self.counts.update(['/odom'])


def node_cpu():
    """minicar 系ノードの CPU 使用率 (%) を名前ごとに。"""
    out = {}
    for p in psutil.process_iter(['pid', 'cmdline']):
        cmd = ' '.join(p.info['cmdline'] or [])
        m = re.search(r'lib/minicar_\w+/(\w+)\.py', cmd)
        if not m:
            continue
        try:
            p.cpu_percent(None)
            out[m.group(1)] = p
        except psutil.Error:
            pass
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=70.0)
    ap.add_argument('--tag', default='run')
    ap.add_argument('--simlog', default='')
    a = ap.parse_args()

    rclpy.init()
    n = Probe()
    procs = node_cpu()
    for p in procs.values():
        p.cpu_percent(None)
    psutil.cpu_percent(None)

    t_end = time.monotonic() + a.seconds
    t0 = time.monotonic()
    while rclpy.ok() and time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    dur = time.monotonic() - t0

    cpu = {}
    for name, p in procs.items():
        try:
            cpu[name] = round(p.cpu_percent(None), 1)
        except psutil.Error:
            pass
    lag = 0
    if a.simlog:
        try:
            with open(a.simlog) as f:
                lag = sum(1 for line in f if '実時間に追いつけて' in line)
        except OSError:
            pass

    res = dict(
        tag=a.tag,
        seconds=round(dur, 1),
        distance_m=round(n.dist, 2),
        laps=n.lap,
        speed_mean=round(sum(n.speeds) / max(1, len(n.speeds)), 3),
        cmd_speed_mean=round(sum(n.cmd_speed) / max(1, len(n.cmd_speed)), 3),
        lane_valid_ratio=round(n.lane_valid / max(1, n.lane_n), 3),
        rates={k: round(v / dur, 1) for k, v in n.counts.items()},
        cpu_total=round(psutil.cpu_percent(None), 1),
        cpu_by_node=dict(sorted(cpu.items(), key=lambda kv: -kv[1])),
        sim_lag_warnings=lag,
        by_zone={k: dict(t=round(v, 1), pct=round(100 * v / max(1e-6, dur), 1),
                         v=round(n.zone_v[k] / max(1e-6, v), 2))
                 for k, v in sorted(n.zone_t.items(), key=lambda kv: -kv[1])},
        by_state={k: dict(t=round(v, 1), pct=round(100 * v / max(1e-6, dur), 1),
                          v=round(n.state_v[k] / max(1e-6, v), 2))
                  for k, v in sorted(n.state_t.items(), key=lambda kv: -kv[1])},
    )
    print(json.dumps(res, ensure_ascii=False, indent=2))
    with open(f'/tmp/camcost_{a.tag}.json', 'w') as f:
        json.dump(res, f, ensure_ascii=False, indent=2)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
