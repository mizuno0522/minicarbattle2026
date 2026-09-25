#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""実車 (または sim) の rosbag から、sim ベンチ (bench_eval.py) と同じ名前の指標を出す。

  python3 tools/bag_eval.py ~/bags/20261010_101500_qualify            # 表示
  python3 tools/bag_eval.py <bag> --json out.json --t0 12.0 --t1 60.0   # 区間を切る [bag 先頭からの秒]

race.launch.py record:=true (既定) の bag をそのまま読む。実車には真値の壁が無いので、
壁余裕は **/fusion/local_map (車体座標の占有格子)** から取る = 「車が見ている壁」までの距離。
センサが壁を見落とせば余裕は大きく出る。sim の clear_* (真値の壁) と同じものではない。
sim で突き合わせた目安 (2026-09-19、同じ走行を bench_eval と比較): 格子ベースの余裕は真値より
約 0.05〜0.10 m 小さく出る (セル 0.05 m と占有の膨らみ)。cte p95 は停止区間を含めると小さく出るので
--t0/--t1 で走行区間を切ること。

  ref_err_p95 / mean / max   /route/status の |lateral_offset_m| (valid のみ)        ← G3(c)・Q5
  clear_min_m / clear_p10_m  占有セルまでの最短距離 (後軸 = base_link 原点から)
  body_clear_min_m / p10     同、車体 3 ディスク (後軸 -0.05/+0.13/+0.30 m、半径 0.095) の外周から
  low_clear_s                clear < 0.15 m だった秒数
  stuck_episodes / rescues   /behavior/stuck の立ち上がり回数 / 3 秒以上続いた回数 (= 規約の救済)
  lap_times                  /last_lap_time
  steer_jitter               /actuator_cmd の steer_norm の 1 階差分 RMS
  speed_mean / max           /odom
"""
import argparse
import json
import math
import os
import sys

import numpy as np

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ('/route/status', '/fusion/local_map', '/behavior/stuck', '/last_lap_time',
          '/actuator_cmd', '/odom')
DISCS = (-0.05, 0.13, 0.30)
BODY_R = 0.095
RESCUE_STUCK_S = 3.0
OCC_TH = 50


def storage_id(bag):
    meta = os.path.join(bag, 'metadata.yaml')
    if os.path.exists(meta):
        for line in open(meta):
            if 'storage_identifier' in line:
                return line.split(':', 1)[1].strip()
    return 'mcap' if any(f.endswith('.mcap') for f in os.listdir(bag)) else 'sqlite3'


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage_id(bag)),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in TOPICS if t in types]
    missing = [t for t in TOPICS if t not in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    t_first = None
    while r.has_next():
        topic, data, t_ns = r.read_next()
        if t_first is None:
            t_first = t_ns
        yield topic, deserialize_message(data, cls[topic]), (t_ns - t_first) * 1e-9
    if missing:
        print(f'★bag に無いトピック: {missing}', file=sys.stderr)


def grid_clearance(msg):
    """占有格子 (車体座標) → (後軸からの最短距離, 車体外周からの最短距離)。占有が無ければ None。"""
    info = msg.info
    data = np.asarray(msg.data, np.int16).reshape(info.height, info.width)
    jj, ii = np.nonzero(data >= OCC_TH)
    if jj.size == 0:
        return None
    x = info.origin.position.x + (ii + 0.5) * info.resolution
    y = info.origin.position.y + (jj + 0.5) * info.resolution
    axle = float(np.hypot(x, y).min())
    body = min(float(np.hypot(x - d, y).min()) for d in DISCS) - BODY_R
    return axle, body


def evaluate(bag, t0, t1):
    err, clr, body, steers, speeds, laps = [], [], [], [], [], []
    low_clear_s, t_prev_map = 0.0, None
    stuck_since, episodes, rescues, longest = None, 0, 0, 0.0
    t_last = 0.0
    for topic, m, t in read(bag):
        t_last = t
        if t < t0 or (t1 is not None and t > t1):
            continue
        if topic == '/route/status':
            if m.valid:
                err.append(abs(m.lateral_offset_m))
        elif topic == '/fusion/local_map':
            c = grid_clearance(m)
            if c is not None:
                clr.append(c[0])
                body.append(c[1])
                if t_prev_map is not None and c[0] < 0.15:
                    low_clear_s += max(0.0, t - t_prev_map)
            t_prev_map = t
        elif topic == '/behavior/stuck':
            if m.data and stuck_since is None:
                stuck_since = t
                episodes += 1
            elif not m.data and stuck_since is not None:
                dur = t - stuck_since
                longest = max(longest, dur)
                rescues += dur >= RESCUE_STUCK_S
                stuck_since = None
        elif topic == '/last_lap_time':
            if m.data > 0.0 and (not laps or abs(laps[-1] - m.data) > 1e-3):
                laps.append(round(float(m.data), 2))
        elif topic == '/actuator_cmd':
            steers.append(float(m.steer_norm))
        elif topic == '/odom':
            speeds.append(abs(m.twist.twist.linear.x))
    if stuck_since is not None:
        dur = t_last - stuck_since
        longest = max(longest, dur)
        rescues += dur >= RESCUE_STUCK_S

    def pct(a, q):
        return round(float(np.percentile(a, q)), 3) if len(a) else None
    st = np.asarray(steers) if len(steers) > 1 else np.zeros(2)
    return dict(
        bag=os.path.abspath(bag), duration_s=round(t_last, 1), window=[t0, t1],
        ref_err_p95=pct(err, 95), ref_err_mean=round(float(np.mean(err)), 4) if err else None,
        ref_err_max=round(float(np.max(err)), 3) if err else None, ref_err_n=len(err),
        clear_min_m=round(min(clr), 3) if clr else None, clear_p10_m=pct(clr, 10),
        body_clear_min_m=round(min(body), 3) if body else None, body_clear_p10_m=pct(body, 10),
        low_clear_s=round(low_clear_s, 2), map_n=len(clr),
        stuck_episodes=episodes, rescues=int(rescues), longest_stuck_s=round(longest, 2),
        lap_times=laps, laps_total_s=round(sum(laps), 2) if laps else None,
        steer_jitter=round(float(np.sqrt(np.mean(np.diff(st) ** 2))), 4),
        speed_mean=round(float(np.mean(speeds)), 3) if speeds else None,
        speed_max=round(float(np.max(speeds)), 3) if speeds else None,
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--t0', type=float, default=0.0, help='評価の開始 [bag 先頭からの秒]')
    ap.add_argument('--t1', type=float, default=None, help='評価の終了')
    ap.add_argument('--json', help='結果を JSON で保存')
    a = ap.parse_args()
    r = evaluate(os.path.expanduser(a.bag), a.t0, a.t1)
    q5 = r['ref_err_p95']
    print(f"bag {r['bag']}  ({r['duration_s']} s)")
    print(f"  参照線偏差  p95 {q5} m  (Q5 合格線 0.195: {'内' if q5 is not None and q5 <= 0.195 else '外'})"
          f"  mean {r['ref_err_mean']}  max {r['ref_err_max']}  n={r['ref_err_n']}")
    print(f"  壁余裕 (占有格子)  後軸 min {r['clear_min_m']} / p10 {r['clear_p10_m']} m   "
          f"車体外周 min {r['body_clear_min_m']} / p10 {r['body_clear_p10_m']} m   <0.15m {r['low_clear_s']} s")
    print(f"  スタック {r['stuck_episodes']} 回  うち 3 秒以上 (救済) {r['rescues']} 回  最長 {r['longest_stuck_s']} s")
    print(f"  周回 {r['lap_times']}  計 {r['laps_total_s']} s   速度 mean {r['speed_mean']} / max {r['speed_max']} m/s"
          f"   舵ジッタ {r['steer_jitter']}")
    if a.json:
        json.dump(r, open(a.json, 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
