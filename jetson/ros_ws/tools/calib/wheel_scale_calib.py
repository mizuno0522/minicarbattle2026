#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""車輪速の縮尺 (手順書 2. 「車輪速較正 ★最重要★」)。

決まった距離をまっすぐ走らせ、車輪の距離 (後輪センサの本数 /sensors/wheel_pulses × 1 本の距離) と比べて
    新しい tire_diameter_m = 今の値 × (真の距離 / 車輪の距離)
を出す (gear_ratio_total・pulses_per_motor_rev は積でしか効かないので tire_diameter_m で吸収してよい)。

方式:
  count  後輪センサ用 (既定)。帯が 1 本光った瞬間を始点 (0 本) にして手でまっすぐ押し、167 本目が光った所で止め、
         進んだ距離をメジャーで測って入れる。本数を決めて距離を読むので、1 本 (30 mm) 単位の誤差が出ない。
  tape   メジャーで測った区間 (既定 5.00 m)。始点と終点で Enter。手で押しても (既定)、--drive で低速で走らせても。
  lidar  前の壁に正対して置き、壁までの距離 (LiDAR の点に直線を当てた垂線の長さ) の変化を真の距離とする。
         メジャーが要らない。3 m 以上動かすこと (LiDAR の距離の誤差 が効くので、短いと縮尺がぶれる)。

「今の値」は起動中の arduino_bridge の tire_diameter_m (取れなければ hw_params.yaml)。
--write で hw_params.yaml の tire_diameter_m を書き換える。2 回以上測って平均するのを勧める (--runs)。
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


class WheelOdo:
    """車輪の距離。後輪センサの生の本数 (/sensors/wheel_pulses) × 1 本の距離を使う。

    /sensors/wheel_distance は本数の間を見積もりで埋めた値なので、較正には生の本数を使う。
    生の本数が来ない古いブリッジのときだけ、そちらを積分する。
    """

    def __init__(self, ros, metres_per_pulse=0.0):
        from std_msgs.msg import Float32, UInt32
        self.mpp = metres_per_pulse
        self.rec = cc.Recorder(ros)
        self.rec.add('ds', '/sensors/wheel_distance', Float32, lambda m: (m.data,), reliable=True)
        self.rec.add('n', '/sensors/wheel_pulses', UInt32, lambda m: (float(m.data),), reliable=True)

    def between(self, t0, t1):
        n = self.rec.array('n', t0, t1)
        if len(n) >= 2 and self.mpp > 0.0 and n[-1, 1] > n[0, 1]:
            count = n[-1, 1] - n[0, 1]
            d = float(count * self.mpp)
            print(f"  数えた本数 {count:.0f}")
            return d, d
        a = self.rec.array('ds', t0, t1)
        return float(np.sum(a[:, 1])) if len(a) else 0.0, float(np.sum(np.abs(a[:, 1]))) if len(a) else 0.0


def front_wall_dist(scan, half_deg=20.0):
    """1 枚のスキャンから前の壁までの垂線の距離 (センサ中心から)。取れなければ nan。"""
    a = scan[0] + np.arange(len(scan[3])) * scan[1]
    pts = cm.scan_points(a, scan[3], max(0.05, scan[2]), 8.0, -math.radians(half_deg), math.radians(half_deg))
    inl, fit = cm.ransac_line(pts, thresh=0.03, iters=120)
    if fit is None:
        return float('nan')
    c, u, n, rms = fit
    d, ang = cm.line_dist_angle(c, u)
    if abs(abs(ang) - math.pi / 2) > math.radians(25):      # 前の壁なら面は横向き (±90 度)
        return float('nan')
    return d


class ScanRec:
    def __init__(self, ros):
        from sensor_msgs.msg import LaserScan
        import threading
        self.lock = threading.Lock()
        self.scans = []
        ros.sub('/scan', LaserScan, self._cb)

    def _cb(self, m):
        with self.lock:
            self.scans.append((time.monotonic(), (m.angle_min, m.angle_increment, m.range_min,
                                                  np.asarray(m.ranges, float))))
            if len(self.scans) > 400:
                self.scans = self.scans[-200:]

    def dist(self, t0, t1):
        with self.lock:
            ss = [s for t, s in self.scans if t0 <= t <= t1]
        d = np.array([front_wall_dist(s) for s in ss])
        d = d[np.isfinite(d)]
        if len(d) < 3:
            return float('nan'), 0.0, len(d)
        return float(np.median(d)), float(np.std(d)), len(d)

    def latest(self):
        with self.lock:
            return self.scans[-1][1] if self.scans else None


def run_count(args, ros, odo):
    """本数を決めて距離を測る。始点も終点も「光った瞬間」に合わせるので、始点の 1 本は数えない"""
    def total():
        n = odo.rec.array('n')
        return int(n[-1, 1]) if len(n) else None
    if total() is None:
        cc.warn("/sensors/wheel_pulses が来ません (arduino_bridge・センサの配線)。")
        return None
    print("  車を少しずつ押し、下の数が 1 増えた (センサの灯が点いた) 所で止め、床に印を付けて Enter → 0 本にする")

    def watch(n0, target):
        while not cc.enter_pressed():
            n = total() - n0
            tail = f" / {target} 本" + ("  ★ ここで止める" if n == target else "  行き過ぎ" if n > target else "") if target else ""
            print(f"\r  >>> {n:4d}{tail}          ", end='', flush=True)
            time.sleep(0.05)
        time.sleep(0.2)
        print()
        return total()
    n0 = watch(total(), 0)
    print(f"  まっすぐ手で押し、{args.count} 本目が点いた所で止めて Enter (行き過ぎても戻さない。そのまま Enter)")
    n = watch(n0, args.count) - n0
    if n != args.count:
        cc.warn(f"{n} 本で止まった。{n} 本として計算する (最後の 1 本が点いた所でなければ、この回は空の Enter で捨てる)。")
    try:
        true = float(input(f"  始点の印から同じ所までの距離 [m] ({n} 本、約 {n * odo.mpp:.2f} m): "))
    except (EOFError, ValueError):
        print("  この回は捨てる")
        return None
    return true, n * odo.mpp, n * odo.mpp


def run_tape(args, ros, odo, act):
    true = args.distance
    cc.wait_enter("\n  車の前端 (どこでもよいが終点でも同じ所) を始点の線に合わせたら")
    t0 = time.monotonic()
    if act:
        act.set_norm(steer=0.0, thr=args.throttle)
        print("  走行中。終点の線に来たら Enter (止まります)。")
    else:
        print(f"  {true:.2f} m 先の終点まで、まっすぐ手で押す (またはテレオペ)。")
    try:
        input("  終点で Enter ")
    except EOFError:
        pass
    if act:
        act.neutral()
        time.sleep(1.0)
        if not cc.ask_yn("  止まった位置は終点の線ちょうどですか? (違うなら n → 実際の距離を入力)", True):
            try:
                true = float(input("  実際に進んだ距離 [m]: "))
            except (EOFError, ValueError):
                return None
    time.sleep(0.3)
    d, dabs = odo.between(t0, time.monotonic())
    return true, d, dabs


def run_lidar(args, ros, odo, scans, act):
    cc.wait_enter("\n  前の壁 (平らな板) に正対させ、3〜5 m 離して置いたら")
    time.sleep(0.3)
    t = time.monotonic()
    time.sleep(1.5)
    d0, s0, n0 = scans.dist(t, time.monotonic())
    if not np.isfinite(d0):
        cc.warn("前の壁が直線として見えません (±20 度に平らな面が要る)。")
        return None
    print(f"  始点: 壁まで {d0:.3f} m (ばらつき {s0 * 1000:.0f} mm, {n0} 枚)")
    stop_at = max(args.stop_dist, d0 - args.max_dist)
    t_move = time.monotonic()
    if act:
        act.set_norm(steer=0.0, thr=args.throttle)
        print(f"  走行中。壁まで {stop_at:.2f} m で自動で止まる (Enter で今すぐ止める)。")
        while True:
            if cc.enter_pressed() or act.expired:
                break
            s = scans.latest()
            dd = front_wall_dist(s) if s is not None else float('nan')
            if np.isfinite(dd) and dd < stop_at:
                break
            # 壁が見えなくなったら止める (それ以上進むと距離が測れない)
            time.sleep(0.05)
        act.neutral()
        time.sleep(1.5)
    else:
        print(f"  壁に向かってまっすぐ手で押す (壁まで {stop_at:.1f} m くらいまで)。止めて手を離したら Enter。")
        try:
            input()
        except EOFError:
            pass
    time.sleep(0.3)
    t = time.monotonic()
    time.sleep(1.5)
    d1, s1, n1 = scans.dist(t, time.monotonic())
    if not np.isfinite(d1):
        cc.warn("終点で壁が見えません。")
        return None
    print(f"  終点: 壁まで {d1:.3f} m (ばらつき {s1 * 1000:.0f} mm, {n1} 枚)")
    d, dabs = odo.between(t_move - 0.2, time.monotonic())
    travel = d0 - d1
    if travel < 2.0:
        cc.warn(f"動いた距離 {travel:.2f} m が短い。LiDAR の距離誤差で縮尺が ±{0.04 / max(travel, 0.1) * 100:.0f} % ぶれる。")
    return travel, d, dabs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('method', nargs='?', default='count', choices=['count', 'tape', 'lidar'])
    ap.add_argument('--count', type=int, default=167, help='count: 進める本数')
    ap.add_argument('--distance', type=float, default=5.0, help='tape: メジャーで測った区間 [m]')
    ap.add_argument('--runs', type=int, default=2, help='何回測るか (平均を取る)')
    ap.add_argument('--drive', action='store_true', help='手で押す代わりに低速で走らせる')
    ap.add_argument('--throttle', type=float, default=0.15, help='--drive の throttle_norm')
    ap.add_argument('--stop-dist', type=float, default=0.8, help='lidar --drive: 壁までこの距離で止める [m]')
    ap.add_argument('--max-dist', type=float, default=4.0, help='lidar: 動かす距離の上限 [m]')
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--yes-floor', action='store_true', help=argparse.SUPPRESS)
    cc.add_actuator_args(ap, max_thr=0.25, max_time=40.0)
    args = ap.parse_args()

    cc.banner(f"車輪速の縮尺 ({args.method})")
    if args.drive and not cc.confirm_floor_drive("まっすぐ低速で走ります (舵は中央)。", args.yes_floor):
        return 1
    ros = cc.RosIO('wheel_scale_calib')
    odo = WheelOdo(ros)
    scans = ScanRec(ros) if args.method == 'lidar' else None
    miss = odo.rec.wait(['ds'], 4.0)
    if miss:
        cc.warn("/sensors/wheel_distance が届きません (arduino_bridge・rpm_ok)。")
    p = cc.PwmParams.load(ros)
    odo.mpp = p.meters_per_pulse()
    cc.info(f"今の tire_diameter_m = {p.tire_d} ({p.source})、gear {p.gear}、pulses/rev {p.ppr}"
            f" → 1 パルス {p.meters_per_pulse() * 1000:.2f} mm")
    act = cc.make_actuator(args, ros) if args.drive else None
    results = []
    try:
        for i in range(args.runs):
            print(f"\n  --- {i + 1}/{args.runs} 回目 ---")
            r = (run_count(args, ros, odo) if args.method == 'count' else
                 run_tape(args, ros, odo, act) if args.method == 'tape' else run_lidar(args, ros, odo, scans, act))
            if act:
                act.neutral()
            if r is None:
                continue
            true, d, dabs = r
            if dabs < 1e-3:
                cc.warn("車輪の距離が 0。後輪センサが数えていない。")
                continue
            if abs(d) < 0.9 * dabs:
                cc.warn("車輪の距離に前後の両方向が混ざっている (指令の符号で向きを決めるので、押し戻すと減る)。")
            nd = cm.tire_diameter_from(true, abs(d), p.tire_d)
            results.append({'true_m': true, 'wheel_m': d, 'scale': true / abs(d), 'tire_d': nd})
            print(f"  真の距離 {true:.3f} m / 車輪の距離 {abs(d):.3f} m → 縮尺 {true / abs(d):.4f}"
                  f" → tire_diameter_m {nd:.4f}")
            if act is not None and act.expired:
                break
    except KeyboardInterrupt:
        print("\n  中断")
    finally:
        if act:
            act.close()
        ros.close()
    if not results:
        return 1
    sc = np.array([r['scale'] for r in results])
    nd = float(p.tire_d * np.mean(sc))
    cc.banner("結果")
    cc.info(f"縮尺 {np.mean(sc):.4f} (回ごと {', '.join(f'{v:.4f}' for v in sc)}、ばらつき {np.ptp(sc) * 100:.1f} %)")
    cc.info(f"tire_diameter_m: {p.tire_d} → {nd:.4f}")
    if args.method == 'count' and len(sc) > 1 and np.ptp(sc) * args.count * p.meters_per_pulse() > 0.010:
        cc.warn("回ごとの距離の差が 10 mm を超える。まっすぐ押せていない・止める所のずれを見直してもう一度。")
    if len(sc) > 1 and np.ptp(sc) > 0.02:
        cc.warn("回ごとの差が 2 % を超える。まっすぐ押せていない・滑り・測り方を見直してもう一度。")
    if abs(np.mean(sc) - 1) > 0.5:
        cc.warn("縮尺が 1 から大きく外れる (減速比の取り違え? 旧構成は 2.6 倍ずれていた)。"
                " gear_ratio_total・pulses_per_motor_rev も見直す (手順書 2.)。")
    cc.save_session('wheel_scale', {'method': args.method, 'runs': results, 'tire_d_old': p.tire_d, 'tire_d_new': nd})
    cc.update_yaml_keys(cc.HW_PARAMS, {'tire_diameter_m': round(nd, 4)}, section='arduino_bridge', write=args.write)
    if args.write:
        cc.restart_note(['arduino_bridge'])
    print("  次: 手順書 2. の「速度ゲインの較正」、9. の 1 周の距離 (縮尺を直した後で測る)。")
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main() or 0)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        sys.exit(130)
