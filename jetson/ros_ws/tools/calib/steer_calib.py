#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ステアの較正。手順書 1. 「PWM 較正」のステアと、12. の舵の実現率の確かめ。

サブコマンド:
  pwm     (既定) 対話式。キーで PWM を少しずつ動かして 中央 (まっすぐ)・左端・右端 (サーボがうならない手前)
          を決め、hw_params.yaml の steer_center_us / steer_left_us / steer_right_us に書く (--write)。
  radius  床の上で一定の舵・低速で円を描き、車輪速とヨーレートから旋回半径 → 実舵角 → 舵の実現率
          (planning.yaml mppi_controller.steer_realization) を出す。車輪速の較正 (wheel_scale_calib) の後で。

PWM の送り方 (calib_common の説明も参照):
  arduino_bridge に us を直接送る口は無い。ROS 経由 (既定) では /actuator_cmd の steer_norm を
  bridge の今の設定から逆算して狙いの us にする。届くのは bridge の [steer_right_us, steer_left_us] の中だけ
  (既定 1100〜1900 は FW のクランプと同じなので全域に届く)。範囲を狭めた後で広げて試すときは
  --serial (bridge を止めて直結) を使う。

キー (pwm):
  a / d : -10 / +10 us      z / c : -2 / +2 us
  1 : 今の値を「中央」に   2 : 今の値を「左端」に   3 : 今の値を「右端」に
  space : 中央 (決めた値) へ戻す     t : 試し (中央→左端→中央→右端→中央)
  w : 終了して書く (--write のとき)   q : 書かずに終了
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


def cmd_pwm(args):
    cc.banner("ステアの PWM 較正 (対話式)")
    print("""
  用意: 前輪を床から浮かせる (載せたままだとタイヤの摩擦で端が分からない)。
        モーターは回さない (スロットルはずっとニュートラル)。
  見方: 中央 = 前輪がまっすぐ (車体の中心線と平行。定規を前輪に当てる)。
        端   = 切った先でサーボが「ジー」とうなる手前 (うなったら 10〜20 us 戻す)。
              うなったまま走るとサーボが焼ける・電池を食う。""")
    if not cc.confirm_wheels_lifted(args.yes_lifted):
        return 1
    ros = None if args.serial else cc.RosIO('steer_calib')
    act = cc.make_actuator(args, ros)
    p = act.p
    center, left, right = p.steer_center, p.steer_left, p.steer_right
    cc.info(f"今の値: center {center} / left {left} / right {right} us   (FW のクランプ {cc.FW_US_MIN}〜{cc.FW_US_MAX})")
    print(__doc__.split('キー (pwm):')[1])
    cur = center
    save = False
    try:
        act.set_us(steer_us=cur, thr_us=p.thr_neutral)
        with cc.RawKeys() as keys:
            while True:
                k = keys.get(0.1)
                if k is None:
                    continue
                step = {'a': -10, 'd': 10, 'z': -2, 'c': 2}.get(k)
                if step:
                    cur = max(cc.FW_US_MIN, min(cc.FW_US_MAX, cur + step))
                elif k == '1':
                    center = cur
                elif k == '2':
                    left = cur
                elif k == '3':
                    right = cur
                elif k == ' ':
                    cur = center
                elif k == 't':
                    for v in (center, left, center, right, center):
                        act.set_us(steer_us=v)
                        print(f"\r  試し: {v} us            ", end='', flush=True)
                        time.sleep(1.0)
                    cur = center
                elif k == 'w':
                    save = True
                    break
                elif k == 'q':
                    break
                act.set_us(steer_us=cur)
                clamp = '  ★FW のクランプ' if cur in (cc.FW_US_MIN, cc.FW_US_MAX) else ''
                print(f"\r  今 {cur:4d} us   中央 {center}  左端 {left}  右端 {right}{clamp}        ",
                      end='', flush=True)
        print()
        if save:
            # 左が本当に左か確かめる
            act.set_us(steer_us=left)
            time.sleep(0.8)
            if not cc.ask_yn("  いま前輪は **左** に切れていますか?"):
                cc.warn("左右が逆。left と right を入れ替えます (steer_norm=+1 が左、の約束)。")
                left, right = right, left
            act.set_us(steer_us=center)
    except KeyboardInterrupt:
        print("\n  中断")
        save = False
    finally:
        act.close()
        if ros:
            ros.close()

    cc.banner("結果")
    cc.info(f"steer_center_us {center} / steer_left_us {left} / steer_right_us {right}")
    span_l, span_r = left - center, center - right
    if span_l * span_r <= 0:
        cc.warn("左端と右端が中央の同じ側にあります。決め直してください。")
        return 1
    asym = abs(abs(span_l) - abs(span_r)) / max(abs(span_l), abs(span_r))
    cc.info(f"振れ幅: 左 {abs(span_l)} us / 右 {abs(span_r)} us (非対称 {asym * 100:.0f} %。bridge は片側ずつ補間するので可)")
    if abs(center - 1500) > 150:
        cc.warn("中央が 1500 から 150 us 以上ずれている。サーボホーンの差し直し (1 歯ずらす) を検討。")
    if not args.write or not save:
        cc.info("(保存するには --write を付けて起動し、w で終える)")
    cc.update_yaml_keys(cc.HW_PARAMS, {'steer_center_us': int(center), 'steer_left_us': int(left),
                                       'steer_right_us': int(right)},
                        section='arduino_bridge', write=bool(args.write and save))
    if args.write and save:
        cc.restart_note(['arduino_bridge'])
    print("""
  続き (手順書 1.): 左端・右端の実舵角を分度器で測り、平均を max_steer_rad として
  control.yaml (lane_follow_controller ほか 3 か所、steer_norm_per_rad = 1/max_steer_rad) と
  planning.yaml (path_follow_controller / mppi_controller) を揃えて直す。舵の実現率は radius でも確かめられる。""")
    return 0


def cmd_radius(args):
    cc.banner("旋回半径から実舵角を確かめる (radius)")
    pl = cc.get_yaml_params(cc.PLANNING_YAML, 'mppi_controller')
    L = float(args.wheelbase or pl.get('wheelbase_m', 0.21))
    dmax = float(pl.get('max_steer_rad', 0.42))
    steers = [float(s) for s in args.steer.split(',')]
    print(f"""
  一定の舵 {steers} (steer_norm) ・スロットル {args.throttle} で円を描く。各 {args.duration:.0f} 秒。
  直径 {2 * L / math.tan(max(0.05, dmax * min(abs(s) for s in steers))):.1f} m くらいの空きが要る。
  車輪速が正しいこと (wheel_scale_calib を先に) が前提。半径 = 車輪速 / ヨーレート。
  ホイールベース {L} m、max_steer_rad {dmax} (planning.yaml mppi_controller)。""")
    if not cc.confirm_floor_drive("車が床の上で円を描きます。", args.yes_floor):
        return 1
    from std_msgs.msg import Float32
    from sensor_msgs.msg import Imu
    ros = cc.RosIO('steer_radius')
    rec = cc.Recorder(ros)
    rec.add('yr', '/imu/yaw_rate', Float32, lambda m: (m.data,))
    rec.add('raw', '/imu/data_raw', Imu, lambda m: (m.angular_velocity.z,))
    miss = rec.wait(['yr', 'raw'], 4.0)
    yr_name = 'yr' if 'yr' not in miss else 'raw'
    if 'yr' in miss and 'raw' in miss:
        cc.warn("/imu/yaw_rate も /imu/data_raw も届きません (mpu9250_node / imu_filter_node)。")
        ros.close()
        return 1
    if yr_name == 'raw':
        cc.info("/imu/yaw_rate が無いので /imu/data_raw の z を使う")
    act = cc.make_actuator(args, ros)
    runs = []
    try:
        for s in steers:
            cc.wait_enter(f"\n  舵 {s:+.2f} で走ります。車を置いたら")
            act.set_norm(steer=s, thr=0.0)
            time.sleep(0.5)
            act.set_norm(steer=s, thr=args.throttle)
            t0 = time.monotonic()
            stopped = False
            while time.monotonic() - t0 < args.duration:
                if cc.enter_pressed():
                    stopped = True
                    break
                time.sleep(0.05)
            t1 = time.monotonic()
            act.neutral()
            ts = t0 + args.settle
            if t1 - ts < 2.0:
                cc.warn("定常の区間が短すぎます (--duration を延ばす)。")
                continue
            yr = rec.array(yr_name, t0=ts, t1=t1)
            # 車輪速は 0.25 s ごとの平均にしてヨーレートと時刻を合わせる
            edges = np.arange(ts, t1, 0.25)
            v = np.array([act.wheel_ds(a, a + 0.25) / 0.25 for a in edges[:-1]])
            w = np.array([np.mean(yr[(yr[:, 0] >= a) & (yr[:, 0] < a + 0.25), 1])
                          if np.any((yr[:, 0] >= a) & (yr[:, 0] < a + 0.25)) else np.nan for a in edges[:-1]])
            ok = np.isfinite(w)
            R = cm.turn_radius(v[ok], w[ok])
            if not np.isfinite(R):
                cc.warn("ヨーレートが小さすぎて半径が出ません。")
                continue
            d_act = cm.steer_angle_from_radius(R, L)
            d_cmd = abs(s) * dmax
            sgn_ok = np.sign(np.nanmedian(w)) == np.sign(s)
            runs.append({'steer': s, 'R_m': R, 'v_mps': float(np.median(v)), 'delta_act_rad': d_act,
                         'delta_cmd_rad': d_cmd, 'realization': d_act / d_cmd, 'sign_ok': bool(sgn_ok)})
            print(f"  舵 {s:+.2f}: 速さ {np.median(v):.2f} m/s  半径 {R:.2f} m  実舵角 {math.degrees(d_act):.1f} 度"
                  f" (指令 {math.degrees(d_cmd):.1f})  実現率 {d_act / d_cmd:.2f}"
                  + ("" if sgn_ok else "  ★回る向きが逆 (steer_norm + が左のはず)"))
            if stopped:
                break
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\n  中断")
    finally:
        act.close()
        ros.close()
    if not runs:
        return 1
    real = float(np.mean([r['realization'] for r in runs]))
    cc.banner("結果")
    cc.info(f"舵の実現率の平均 {real:.2f} (左右で違うなら steer_left/right_us の振れ幅を見直す)")
    for side in (1, -1):
        rs = [r['realization'] for r in runs if np.sign(r['steer']) == side]
        if rs:
            cc.info(f"  {'左' if side > 0 else '右'}: {np.mean(rs):.2f}")
    cc.info("低速の円は滑りが小さいので実現率は運動学そのもの。手順書 12. の静止での分度器の値と比べる。")
    cc.save_session('steer_radius', {'runs': runs, 'wheelbase': L, 'max_steer_rad': dmax})
    cc.update_yaml_keys(cc.PLANNING_YAML, {'steer_realization': round(real, 2)},
                        section='mppi_controller', write=args.write)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd')
    p = sub.add_parser('pwm', help='中央・左右端の PWM (対話式)')
    p.add_argument('--write', action='store_true')
    p.add_argument('--yes-lifted', action='store_true', help=argparse.SUPPRESS)
    cc.add_actuator_args(p, max_thr=0.0, max_time=600.0)
    r = sub.add_parser('radius', help='一定舵で円を描いて実舵角を出す (床の上)')
    r.add_argument('--steer', default='0.5,-0.5', help='steer_norm のカンマ区切り')
    r.add_argument('--throttle', type=float, default=0.15)
    r.add_argument('--duration', type=float, default=10.0, help='1 回の走行時間 [s]')
    r.add_argument('--settle', type=float, default=3.0, help='最初のこの秒数は捨てる (定常になるまで)')
    r.add_argument('--wheelbase', type=float, default=None)
    r.add_argument('--write', action='store_true', help='steer_realization を planning.yaml に書く')
    r.add_argument('--yes-floor', action='store_true', help=argparse.SUPPRESS)
    cc.add_actuator_args(r, max_thr=0.3, max_time=90.0)
    args = ap.parse_args()
    if args.cmd is None:
        args = ap.parse_args(['pwm'] + sys.argv[1:])
    try:
        return cmd_pwm(args) if args.cmd == 'pwm' else cmd_radius(args)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        return 130


if __name__ == '__main__':
    sys.exit(main() or 0)
