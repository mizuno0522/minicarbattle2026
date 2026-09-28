#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""試走の rosbag に、持ち帰って解析するトピックが揃っているかを現地で確かめる。

  python3 tools/bag_check.py ~/bags/20261010_101500_qualify      # 1 本
  python3 tools/bag_check.py ~/bags/20261010_*                   # まとめて

metadata.yaml (bag を正しく閉じたときに書かれる) の件数から周期を出す。metadata.yaml が無い
bag は途中で切れている (電源断・kill -9)。`ros2 bag reindex <bag> -s sqlite3` で作り直せる。
必須が欠けたら「★」を出して終了コード 1。手順は docs/rosbag_trial_1010.md。
"""
import glob
import os
import sys

import rosbag2_py

# (トピック, 下限 Hz, 何に使うか)。下限 0 は「入っていればよい」(事象でだけ出る・起動時に 1 回)
REQUIRED = (
    # 生のセンサ: 持ち帰って自己位置を計算し直すのに要る
    ('/scan', 10.0, 'LiDAR 生データ (地図照合・再位置決めの再計算)'),
    ('/imu/data_raw', 50.0, 'IMU 生データ (ヨー・加速度)'),
    ('/sensors/wheel_distance', 10.0, '車輪の積算距離 (タイヤ径の較正 ③)'),
    ('/vehicle_status', 4.0, 'Arduino の状態 (5 Hz)'),
    ('/sensors/tof_left', 5.0, 'ToF 左'), ('/sensors/tof_right', 5.0, 'ToF 右'),
    ('/sensors/tof_fl', 5.0, 'ToF 左前'), ('/sensors/tof_fr', 5.0, 'ToF 右前'),
    ('/sensors/sonar_front', 5.0, '超音波 前'), ('/sensors/sonar_rear', 5.0, '超音波 後'),
    ('/tf_static', 0.0, 'LiDAR の取付 (base_link → laser)'),
    # 指令
    ('/drive_cmd', 29.5, '採用された走行指令 (制御周期の判定 S5)'),
    ('/actuator_cmd', 20.0, 'アクチュエータへの指令 (舵の較正 ②)'),
    # 推定
    ('/odom', 10.0, '車輪 + IMU の推測航法'),
    ('/fusion/odom', 14.0, '地図照合で補正した自己位置 (15 Hz 設計)'),
    ('/fusion/state', 5.0, '照合の適合度・鮮度・free_ahead'),
    ('/fusion/local_map', 5.0, '局所格子 (壁余裕 bag_eval)'),
    ('/route/status', 10.0, '参照線からのずれ・進捗・逆走'),
    ('/lap_count', 0.0, '周回'),
    # 行動
    ('/behavior/state', 0.0, 'BT の行動'),
    ('/active_controller', 5.0, '選ばれた追従器'),
    ('/behavior/stuck', 0.0, 'スタック判定 (救済)'),
)
# 構成で有無が変わるもの (無くても ★ にしない)
OPTIONAL = (
    ('/camera/image_raw/compressed', 10.0, 'カメラ録画 (JPEG 15 Hz)'),
    ('/mppi/diag', 29.5, 'MPPI の自己診断 (use_mppi:=true のとき)'),
    ('/mppi/healthy', 0.0, 'MPPI の健全性 (use_mppi:=true のとき)'),
    ('/plan/status', 10.0, 'local_planner (PP の枝)'),
    ('/behavior/recovery_state', 0.0, '脱出の状態 (出たときだけ)'),
    ('/behavior/turnaround_state', 0.0, '切り返しの状態 (出たときだけ)'),
    ('/last_lap_time', 0.0, '周回タイム'),
)


def storage_id(bag):
    meta = os.path.join(bag, 'metadata.yaml')
    if os.path.exists(meta):
        for line in open(meta):
            if 'storage_identifier' in line:
                return line.split(':', 1)[1].strip()
    return 'mcap' if any(f.endswith('.mcap') for f in os.listdir(bag)) else 'sqlite3'


def check(bag):
    bag = bag.rstrip('/')
    if not os.path.exists(os.path.join(bag, 'metadata.yaml')):
        print(f'★ {bag}: metadata.yaml が無い (正しく閉じていない)。'
              f'`ros2 bag reindex {bag} -s {storage_id(bag)}` で作り直してから再確認')
        return False
    info = rosbag2_py.Info().read_metadata(bag, storage_id(bag))
    dur = info.duration.total_seconds() if hasattr(info.duration, 'total_seconds') \
        else info.duration.nanoseconds * 1e-9
    counts = {t.topic_metadata.name: t.message_count for t in info.topics_with_message_count}
    size = sum(os.path.getsize(os.path.join(bag, f)) for f in os.listdir(bag))
    print(f'== {os.path.basename(bag)}: {dur:.1f} s・{size / 1e6:.0f} MB・{len(counts)} トピック')
    ok = True
    for req, table in ((True, REQUIRED), (False, OPTIONAL)):
        for name, hz_min, what in table:
            n = counts.get(name, 0)
            hz = n / dur if dur > 0 else 0.0
            if n == 0:
                mark = '★無い' if req else '  無い'
                ok = ok and not req
            elif hz_min > 0 and hz < hz_min:
                mark = '★遅い' if req else '  遅い'
                ok = ok and not req
            else:
                mark = '  OK  '
            print(f'  {mark} {name:28s} {n:7d} 件 {hz:6.1f} Hz (下限 {hz_min:4.1f})  {what}')
    return ok


def main():
    bags = [b for a in sys.argv[1:] for b in sorted(glob.glob(os.path.expanduser(a)))]
    if not bags:
        print(__doc__)
        sys.exit(2)
    bad = [b for b in bags if not check(b)]
    print(f'\n{len(bags) - len(bad)}/{len(bags)} 本 OK' + (f'  ★ {", ".join(map(os.path.basename, bad))}' if bad else ''))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
