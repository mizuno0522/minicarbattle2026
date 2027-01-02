#!/usr/bin/env python3
"""
本物の ROS 2 で sim.launch.py を起動し、run.py と同じ項目と MPPI の計算時間を採点する (Jetson・Docker 用)。

  python3 ros_eval.py [--time 60] [--case 0|1|2] [--line near|outer] [--trace 出力.npy] [追加の引数:=値 ...]

起動 → /run の購読者がそろうのを待つ → 3 秒待つ → スタート → 予選終了か時間切れで止める。
自分が起動した launch だけを止める。最後の 1 行 (RESULT) が結果、launch のログは --log で指定した所。
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from minicar_msgs.msg import RaceStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray

from eval import CAR, CASE, LINE


def main():
    av, o = sys.argv[1:], {}
    for k, d in (('--time', '60'), ('--case', '2'), ('--line', 'near'), ('--v', '3.0'), ('--log', '/tmp/ros_eval.log'), ('--trace', '')):
        o[k] = d
        if k in av:
            i = av.index(k)
            av.pop(i)
            o[k] = av.pop(i)
    args = {**dict(a.split(':=', 1) for a in [*CAR, 'mode:=qualify', *LINE[o['--line']], f"v_max:={o['--v']}", *CASE[o['--case']], *av]), 'rviz': 'false'}
    log = open(o['--log'], 'w')
    lp = subprocess.Popen(['ros2', 'launch', 'minicar_sim', 'sim.launch.py', *[f'{k}:={v}' for k, v in args.items()]],
                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    n = Node('ros_eval')
    s = dict(phase=0, laps=[], count=0, rec=0, hits=0.0, solve=[], e=[], vmax=0.0, fus=None, sure=[], t=None, gap=[], healthy=0, still=0, trace=[])

    def race(m):
        if m.lap_count > s['count']:
            s['laps'].append(round(m.last_lap_time_s, 2))
        s.update(phase=m.phase, count=m.lap_count, rec=m.recovery_count)

    def truth(m):
        p, v, now = m.pose.pose.position, m.twist.twist.linear.x, time.monotonic()
        s['vmax'] = max(s['vmax'], v)
        if o['--trace']:                  # t x y yaw v 周 接触の数 段階 推定x 推定y
            q = m.pose.pose.orientation
            s['trace'].append((now, p.x, p.y, 2 * math.atan2(q.z, q.w), v, s['count'], s['hits'], s['phase'], *(s['fus'] or (math.nan, math.nan))))
        if s['phase'] == RaceStatus.PHASE_RACING:
            if s['t']:
                s['gap'].append(now - s['t'])
                s['still'] += (now - s['t']) * (abs(v) < 0.05)
            s['t'] = now
            if s['fus'] and abs(v) > 0.05:
                s['e'].append(math.hypot(p.x - s['fus'][0], p.y - s['fus'][1]))
    n.create_subscription(RaceStatus, '/race_status', race, 10)
    n.create_subscription(Odometry, '/sim/odom_truth', truth, 20)
    n.create_subscription(Odometry, '/fusion/odom', lambda m: s.update(fus=(m.pose.pose.position.x, m.pose.pose.position.y)), 10)
    n.create_subscription(Float32, '/sim/wall_hits', lambda m: s.update(hits=m.data), 10)
    n.create_subscription(Bool, '/fusion/pose_sure', lambda m: s['sure'].append(m.data), 10)
    n.create_subscription(Bool, '/mppi/healthy', lambda m: s.update(healthy=s['healthy'] + (not m.data and s['phase'] == RaceStatus.PHASE_RACING)), 10)
    n.create_subscription(Float32MultiArray, '/mppi/diag', lambda m: s['solve'].append(m.data[1]) if s['phase'] == RaceStatus.PHASE_RACING else None, 10)
    run = n.create_publisher(Bool, '/run', 10)

    def spin(sec, until=lambda: False):
        end = time.monotonic() + sec
        while time.monotonic() < end and not until() and lp.poll() is None:
            rclpy.spin_once(n, timeout_sec=0.05)
        return until()
    try:
        up = spin(90, lambda: run.get_subscription_count() >= 3 and s['fus'] is not None)
        if up:
            spin(3.0)
            for _ in range(3):
                run.publish(Bool(data=True))
                spin(0.3)
            spin(float(o['--time']), lambda: s['phase'] == RaceStatus.PHASE_FINISHED)
        q = lambda a, p, k=1.0: round(float(np.percentile(a, p)) * k, 1) if len(a) else None  # noqa: E731
        print('RESULT', json.dumps(dict(
            line=o['--line'], case=o['--case'], started=up, finished=s['phase'] == RaceStatus.PHASE_FINISHED, laps=s['laps'], wall_hits=int(s['hits']),
            recovery=s['rec'], stopped_s=round(s['still'], 1), vmax=round(s['vmax'], 2), err95_cm=q(s['e'], 95, 100),
            sure=round(float(np.mean(s['sure'])), 2) if s['sure'] else None, solve_ms=dict(p50=q(s['solve'], 50), p95=q(s['solve'], 95), max=q(s['solve'], 100)),
            unhealthy=s['healthy'], truth_gap_ms_p99=q(s['gap'], 99, 1000), load=[round(v, 1) for v in os.getloadavg()]), ensure_ascii=False))
    finally:
        if o['--trace']:
            np.save(o['--trace'], np.array(s['trace'], float))
        if lp.poll() is None:
            os.killpg(lp.pid, signal.SIGINT)
            try:
                lp.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(lp.pid, signal.SIGKILL)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
