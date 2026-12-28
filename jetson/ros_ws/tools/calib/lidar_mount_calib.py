#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LiDAR の取付 (手順書 0b.、fusion.yaml の lidar_mount_x_m / lidar_mount_y_m / lidar_mount_yaw_rad)。

置き方:
  横の壁 (--side left|right --side-dist D): コースのまっすぐな板に車体を **平行に** 置く。
      壁の線の傾き → 取付の向き (yaw) のずれ、壁までの距離の差 → 横のずれ (y)。
  前の壁 (--front-dist D): 車体を板に **直角に** (正対して) 置く。距離の差 → 前後のずれ (x)。
  コースの角に置けば両方を 1 回で測れる (横と前の両方を指定)。

D はメジャーで測る。既定では「車体の側面 (前面) から壁まで」を入れ、車体の半幅・前端の位置を足して
base_link (車体中心 = 前後輪の中間・車幅の中心) からの距離に直す:
  --body-half-width (既定 0.11 = 車幅 0.22 の半分)、--front-overhang (base_link から車体前端まで。既定 0.20)
base_link からの距離を直接入れるなら --from-center。

書く値 (--write): fusion.yaml の lidar_mount_*。sim (minicar_sim/config/sim.yaml の lidar_mount_x_m /
lidar_mount_y_m) にも同じ値を入れる約束 (手順書 0b.) なので --also-sim で併せて書く。
lidar.launch.py は fusion.yaml の値で base_link → laser の TF を出すので、書いたら LiDAR と fusion を再起動。
"""

import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc           # noqa: E402
import calib_math as cm             # noqa: E402


def collect(seconds=3.0):
    from sensor_msgs.msg import LaserScan
    ros = cc.RosIO('lidar_mount_calib')
    scans = []

    def cb(m):
        scans.append((m.angle_min, m.angle_increment, m.range_min, m.range_max, np.asarray(m.ranges, float),
                      m.header.frame_id))
    ros.sub('/scan', LaserScan, cb)
    t0 = time.monotonic()
    while not scans and time.monotonic() - t0 < 5.0:
        time.sleep(0.05)
    if not scans:
        ros.close()
        sys.exit("/scan が届きません (lidar.launch.py / rplidar_node)。")
    scans.clear()
    time.sleep(seconds)
    ros.close()
    return scans


def median_scan(scans):
    """同じ角度の並びのスキャンを角度ごとの中央値にまとめる (inf は無視)。"""
    a0, inc, rmin, rmax, _, frame = scans[0]
    R = np.array([s[4] for s in scans if len(s[4]) == len(scans[0][4])])
    R = np.where(np.isfinite(R), R, np.nan)
    with np.errstate(all='ignore'):
        med = np.nanmedian(R, axis=0)
    ang = a0 + np.arange(R.shape[1]) * inc
    return ang, med, rmin, rmax, frame


def wall_fit(ang, r, rmin, center_deg, half_deg, max_r):
    pts = cm.scan_points(ang, np.nan_to_num(r, nan=np.inf), max(0.05, rmin), max_r,
                         math.radians(center_deg - half_deg), math.radians(center_deg + half_deg))
    inl, fit = cm.ransac_line(pts, thresh=0.015, iters=500)
    if fit is None:
        return None
    c, u, n, rms = fit
    d, a = cm.line_dist_angle(c, u)
    return {'d': d, 'ang': a, 'rms': rms, 'n': int(inl.sum()), 'n_all': len(pts),
            'span': float(np.ptp((pts[inl] - c) @ u))}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--side', choices=['left', 'right'], help='平行に置いた壁がどちら側か')
    ap.add_argument('--side-dist', type=float, help='車体の側面 (--from-center なら車体中心線) から横の壁まで [m]')
    ap.add_argument('--front-dist', type=float, help='車体の前端 (--from-center なら base_link) から前の壁まで [m]')
    ap.add_argument('--from-center', action='store_true', help='距離を base_link から測った')
    ap.add_argument('--body-half-width', type=float, default=0.11)
    ap.add_argument('--front-overhang', type=float, default=0.20, help='base_link から車体前端まで [m]')
    ap.add_argument('--seconds', type=float, default=3.0, help='記録時間 [s]')
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--also-sim', action='store_true', help='sim.yaml の lidar_mount_x_m / y_m も書く')
    args = ap.parse_args()
    if not args.side and args.front_dist is None:
        ap.error("--side と --side-dist、または --front-dist のどちらか (両方でも) を指定")
    if args.side and args.side_dist is None:
        ap.error("--side には --side-dist が要る")

    cc.banner("LiDAR の取付")
    print("""
  車を壁 (コースの板。まっすぐで 1 m 以上続く所) のそばに置き、触らない。
  横の壁なら車体を平行に (前後の車輪の外側から壁までを両方測って同じに)、前の壁なら正対させる。""")
    cc.wait_enter("  置いたら")
    scans = collect(args.seconds)
    ang, r, rmin, rmax, frame = median_scan(scans)
    cc.info(f"スキャン {len(scans)} 枚 / {len(ang)} 本 (frame_id '{frame}'、{math.degrees(ang[0]):.0f}〜"
            f"{math.degrees(ang[-1]):.0f} 度)")
    cur = cc.get_yaml_params(cc.FUSION_YAML, 'sensor_fusion')
    cc.info(f"今の値: x {cur.get('lidar_mount_x_m')} / y {cur.get('lidar_mount_y_m')} / yaw {cur.get('lidar_mount_yaw_rad')}")
    if frame == 'base_link':
        cc.info("(frame_id が base_link = sim。sim の /scan は取付を既に当てて出している。sim で試すときは"
                " sim.yaml の lidar_mount_* を 0 以外にすると、その値が出てくるはず)")

    side = front = None
    res = {}
    if args.side:
        D = args.side_dist + (0 if args.from_center else args.body_half_width)
        c = 90.0 if args.side == 'left' else -90.0
        w = wall_fit(ang, r, rmin, c, 35.0, 2.0)
        other = wall_fit(ang, r, rmin, -c, 35.0, 2.0)
        if w is None:
            cc.warn(f"{args.side} 側に壁の直線が見つかりません。")
            if other is not None and other['d'] < 1.0:
                cc.warn(f"反対側 ({'right' if args.side == 'left' else 'left'}) に {other['d']:.2f} m の壁が見える。"
                        "左右の指定違い、または LiDAR が裏返し (スキャンの向きが逆) かもしれない。")
            return 1
        cc.info(f"横の壁: 距離 {w['d']:.3f} m、線の向き {math.degrees(w['ang']):+.2f} 度、"
                f"点 {w['n']}/{w['n_all']}、当てはまり rms {w['rms'] * 1000:.1f} mm")
        if w['rms'] > 0.01:
            cc.warn("壁の点が直線から 1 cm 以上ばらつく (板の継ぎ目・反りか、壁以外の物)。")
        side = (args.side, w['d'], w['ang'], D)
        res['side'] = w
    if args.front_dist is not None:
        D = args.front_dist + (0 if args.from_center else args.front_overhang)
        w = wall_fit(ang, r, rmin, 0.0, 30.0, 3.0)
        if w is None:
            cc.warn("前に壁の直線が見つかりません。")
            return 1
        cc.info(f"前の壁: 距離 {w['d']:.3f} m、線の向き {math.degrees(w['ang']):+.2f} 度、"
                f"点 {w['n']}/{w['n_all']}、rms {w['rms'] * 1000:.1f} mm")
        front = (w['d'], w['ang'], D)
        res['front'] = w

    m = cm.lidar_mount_from_walls(side=side, front=front)
    cc.banner("結果")
    upd = {}
    if 'yaw_rad' in m:
        cc.info(f"lidar_mount_yaw_rad = {m['yaw_rad']:+.4f} ({math.degrees(m['yaw_rad']):+.2f} 度)")
        if 'yaw_disagree_deg' in m:
            cc.info(f"  (横の壁と前の壁で {m['yaw_disagree_deg']:.2f} 度の食い違い = 置き方の直角の誤差)")
        if abs(math.degrees(m['yaw_rad'])) > 5:
            cc.warn("5 度以上ずれている。車体の置き方 (平行) を確かめ、本当なら取付を直す方がよい。")
        upd['lidar_mount_yaw_rad'] = round(m['yaw_rad'], 4)
    if 'y_m' in m:
        cc.info(f"lidar_mount_y_m = {m['y_m']:+.3f}  (左が正。車体中心線上なら 0)")
        upd['lidar_mount_y_m'] = round(m['y_m'], 3)
    if 'x_m' in m:
        cc.info(f"lidar_mount_x_m = {m['x_m']:+.3f}  (前が正)")
        upd['lidar_mount_x_m'] = round(m['x_m'], 3)
        if m['x_m'] < 0:
            cc.warn("LiDAR が車体中心より後ろと出た。前端までの距離 (--front-overhang) を確かめる。")
    if 'x_m' not in m:
        cc.info("lidar_mount_x_m は前の壁 (--front-dist) で測る。")
    cc.info("※ yaw と y は互いに効く: 車体が壁と平行でないと、その角度がそのまま yaw に入る。")
    cc.save_session('lidar_mount', {**res, **m, 'args': vars(args)})
    cc.update_yaml_keys(cc.FUSION_YAML, upd, section='sensor_fusion', write=args.write)
    sim_upd = {k: v for k, v in upd.items() if k in ('lidar_mount_x_m', 'lidar_mount_y_m')}
    if args.also_sim and sim_upd:
        cc.update_yaml_keys(cc.SIM_YAML, sim_upd, section='vehicle_sim', write=args.write)
    elif sim_upd:
        cc.info("sim.yaml (vehicle_sim の lidar_mount_x_m / y_m) にも同じ値を入れる約束 (--also-sim)。")
    if args.write:
        cc.restart_note(['lidar.launch.py (TF)', 'sensor_fusion'])
    print("  確かめ (手順書 0b.): 前の壁に正対して ros2 topic echo /fusion/state --once の free_ahead_m が実測と合うこと。")
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main() or 0)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        sys.exit(130)
