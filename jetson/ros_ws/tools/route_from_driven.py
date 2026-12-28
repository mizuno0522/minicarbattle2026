#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""車が実際に走った線を、区間を限って参照線 (route.yaml) に取り込む。

参照線を車が追い切れない区間 (S 字が詰まっている所など) では、車は内側を切って走る。壁余裕が
保たれているなら、その「実際に走れている線」を参照線にするほうが、追従誤差 (cte) が減り、
MPPI も無理な線を追わずに済む。全周を置き換えるのではなく、箱で指定した区間だけを差し替える。

  # 1) 走行の記録 (sim を回しながら /odom を CSV に落とす)
  python3 tools/route_from_driven.py record --out scratchpad/driven.csv --laps 4
  # 2) 候補の生成 (alpha = 取り込む割合。1.0 で実走行の線そのもの)
  python3 tools/route_from_driven.py build --driven scratchpad/driven.csv --alpha 1.0 \
      --box 6.3 1.9 9.2 4.4 --out scratchpad/routes/route_driven1.0.yaml

手順: 参照線の各点で、実走行の点群 (2 周目以降) の法線方向のずれを平均 → 区間の端は taper で 0 に戻す →
軽く平滑化 → make_route.py と同じ「壁から 0.30 m 未満は押し戻す」をかける。
"""
import argparse
import csv
import math
import os
import sys

import numpy as np
import yaml

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))   # ros_ws (前は /home/jetson/ros_ws 固定で Jetson でしか動かなかった)
ROUTE = f'{WS}/src/minicar_planning/config/route.yaml'


def cmd_record(a):
    import signal
    import subprocess
    sys.path.insert(0, f'{WS}/src/minicar_sim/scripts')
    import benchmark
    rec = subprocess.Popen([sys.executable, os.path.abspath(__file__), '_odom', '--out', a.out])
    args = dict(fusion='true', qualify_laps='99', rviz='false', use_lidar='true',
                use_camera='false', narrow_divider='true', arrow_dir='center')
    if a.tof:                                  # LiDAR なし (ToF + 超音波 + カメラ) で記録する
        args.update(use_lidar='false', range_sensors='all', use_camera='true')
    r = benchmark.run_one('qualify_tof' if a.tof else 'qualify_nocam', args, a.laps, 60 + 20 * a.laps, 'driven')
    rec.send_signal(signal.SIGINT)
    rec.wait(timeout=15)
    print('bench:', {k: r.get(k) for k in ('score_s', 'ref_err_p95', 'body_clear_min_m', 'rescues', 'contacts')})


def cmd_odom(a):
    import rclpy
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node('driven_recorder')
    f = open(a.out, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'x', 'y', 'v'])

    def cb(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        w.writerow([f'{t:.3f}', f'{m.pose.pose.position.x:.4f}', f'{m.pose.pose.position.y:.4f}',
                    f'{m.twist.twist.linear.x:.3f}'])
    node.create_subscription(Odometry, '/odom', cb, 50)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    f.close()


def cmd_build(a):
    sys.path.insert(0, f'{WS}/src/minicar_planning/scripts')
    import make_route as mr
    data = yaml.safe_load(open(a.route))
    R = np.asarray(data[a.name]['waypoints'], float)
    D = np.asarray([[float(r['x']), float(r['y']), float(r['v'])] for r in csv.DictReader(open(a.driven))])
    D = D[D[:, 2] > 0.3]                      # 停止中を除く
    # 1 周目 (発進) を捨てる: 走行距離で参照線 1 周ぶん
    seg = np.hypot(*np.diff(D[:, :2], axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    D = D[cum > float(data[a.name]['total_length_m'])][:, :2]
    n = len(R)
    tang = np.roll(R, -1, axis=0) - np.roll(R, 1, axis=0)
    tang /= np.maximum(1e-9, np.linalg.norm(tang, axis=1))[:, None]
    nrm = np.column_stack([-tang[:, 1], tang[:, 0]])
    x0, y0, x1, y1 = a.box
    inside = (R[:, 0] >= x0) & (R[:, 0] <= x1) & (R[:, 1] >= y0) & (R[:, 1] <= y1)
    for ex in (a.exclude or []):       # 設計した線を守りたい区間 (ギミックの避け方など) は取り込まない
        inside &= ~((R[:, 0] >= ex[0]) & (R[:, 0] <= ex[2]) & (R[:, 1] >= ex[1]) & (R[:, 1] <= ex[3]))
    off = np.zeros(n)
    for i in np.nonzero(inside)[0]:
        d = D - R[i]
        along = d @ tang[i]
        near = (np.abs(along) < 0.06) & (np.linalg.norm(d, axis=1) < 0.6)
        if near.sum() >= 2:
            off[i] = float(np.mean(d[near] @ nrm[i]))
    # 区間の端を taper で 0 へ
    ds = np.hypot(*(np.roll(R, -1, axis=0) - R).T)
    w = inside.astype(float)
    k = max(1, int(a.taper / max(1e-6, ds.mean())))
    ker = np.ones(2 * k + 1) / (2 * k + 1)
    w = np.convolve(np.concatenate([w[-k:], w, w[:k]]), ker, 'valid')
    off = np.convolve(np.concatenate([off[-k:], off, off[:k]]), ker, 'valid') * np.clip(w * 1.5, 0, 1)
    P = R + (a.alpha * off)[:, None] * nrm
    pts = [(float(x), float(y)) for x, y in P]
    pts = mr.smooth(mr.resample(pts, 0.06), iters=6, w=0.2)
    pts, n_push, clr0 = mr.push_off_walls(pts)
    pts = mr.resample(pts, 0.06)
    seg = np.hypot(*np.diff(np.asarray(pts), axis=0).T)
    data[a.name] = dict(waypoints=[[round(x, 3), round(y, 3)] for x, y in pts],
                        total_length_m=round(float(seg.sum()), 3), width_m=data[a.name]['width_m'])
    with open(a.out, 'w') as f:
        f.write('# route_from_driven.py が生成 (実走行の線を区間限定で取り込んだ参照線)。\n')
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)
    print(f'{a.name}: alpha {a.alpha} 箱 {a.box}  ずれ max {np.abs(off).max():.3f} m  '
          f'全長 {float(data[a.name]["total_length_m"]):.2f} m (元 {float(np.hypot(*np.diff(R, axis=0).T).sum()):.2f})  '
          f'押し戻し {n_push} 点  壁余裕 min {mr.min_wall_clearance(pts):.3f} m → {a.out}')


def cmd_margin(a):
    """箱の中だけ、壁からの余裕を make_route.py の既定 (0.30 m) より広く取る。位置が不確かな壁の前で使う。"""
    sys.path.insert(0, f'{WS}/src/minicar_planning/scripts')
    import make_route as mr
    data = yaml.safe_load(open(a.route))
    x0, y0, x1, y1 = a.box
    for name in a.names.split(','):
        p = np.asarray(data[name]['waypoints'], float)
        idx = np.nonzero((p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1))[0]
        if idx.size == 0:
            continue
        q, n_push, _ = mr.push_off_walls([tuple(v) for v in p[idx]], min_clear=a.clear)
        q = np.asarray(q)
        k = 6                                   # 箱の端は元の線へなだらかに戻す
        for j in range(len(q)):
            w = min(1.0, (j + 1) / k, (len(q) - j) / k)
            p[idx[j]] = (1 - w) * p[idx[j]] + w * q[j]
        # なめらかにするのは箱のまわり (前後 10 点) だけ。前は線の全部をなめらかにしていて、箱の外も最大 7 cm 動いていた
        w0, w1 = max(0, idx[0] - 10), min(len(p), idx[-1] + 11)
        for _ in range(4):
            q = p.copy()
            q[w0 + 1:w1 - 1] = p[w0 + 1:w1 - 1] + 0.2 * (0.5 * (p[w0:w1 - 2] + p[w0 + 2:w1]) - p[w0 + 1:w1 - 1])
            p = q
        # 参照線は 1 周で閉じた線。閉じる区間 (最後の点 → 最初の点) も入れて打ち直す。前は開いた線として打ち直していて、
        # make_route.resample (endpoint=False) が 1 回ごとに線の終わりを 0.06〜0.15 m 削っていた
        pts = mr.resample([tuple(v) for v in np.vstack([p, p[:1]])], 0.06)
        seg = np.hypot(*np.diff(np.asarray(pts), axis=0).T)
        data[name] = dict(waypoints=[[round(x, 3), round(y, 3)] for x, y in pts],
                          total_length_m=round(float(seg.sum()), 3), width_m=data[name]['width_m'])
        print(f'{name}: 箱 {a.box} の壁余裕 {a.clear} m  押し戻し {n_push} 点  全長 {float(seg.sum()):.2f} m')
    with open(a.out, 'w') as f:
        f.write('# make_route_driven.sh が生成 (make_route.py → 実走行の線の取り込み → 局所の壁余裕)。手で編集しない。\n')
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record'); r.add_argument('--out', required=True); r.add_argument('--laps', type=int, default=4); r.add_argument('--tof', action='store_true')
    o = sub.add_parser('_odom'); o.add_argument('--out', required=True)
    b = sub.add_parser('build')
    b.add_argument('--driven', required=True); b.add_argument('--route', default=ROUTE)
    b.add_argument('--name', default='shortcut'); b.add_argument('--alpha', type=float, default=1.0)
    b.add_argument('--box', type=float, nargs=4, required=True, metavar=('X0', 'Y0', 'X1', 'Y1'))
    b.add_argument('--exclude', type=float, nargs=4, action='append', metavar=('X0', 'Y0', 'X1', 'Y1'),
                   help='取り込まない箱 (複数可)。④滑り板まわりなど、設計した避け方を守る区間')
    b.add_argument('--taper', type=float, default=0.5); b.add_argument('--out', required=True)
    g = sub.add_parser('margin')
    g.add_argument('--route', default=ROUTE); g.add_argument('--out', required=True)
    g.add_argument('--box', type=float, nargs=4, required=True, metavar=('X0', 'Y0', 'X1', 'Y1'))
    g.add_argument('--clear', type=float, required=True, help='箱の中での壁からの余裕 [m]')
    g.add_argument('--names', default='shortcut,outer', help='直す線 (カンマ区切り)。既定は make_route.py が作る 2 本')
    a = ap.parse_args()
    {'record': cmd_record, '_odom': cmd_odom, 'build': cmd_build, 'margin': cmd_margin}[a.cmd](a)


if __name__ == '__main__':
    main()
