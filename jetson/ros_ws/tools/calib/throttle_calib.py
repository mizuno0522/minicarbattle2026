#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""スロットル・ESC の較正 (車輪を浮かせて)。手順書 1. 「PWM 較正」のスロットル。

測るもの:
  1. ニュートラルで車輪が止まっているか (止まらない = ESC のニュートラルがずれている)
  2. 前進が始まる PWM (デッドバンドの上端) を 5 us 刻みで探す → cmd_arbiter.min_throttle_to_move
  3. 前進指令で車輪が「前に」回るか (人が見て答える。RPM センサは向きが分からず、
     arduino_bridge は指令の符号で車輪速の符号を決めているので、数値では向きの間違いが分からない)
  4. 後退が始まる PWM。前進の後の後退は FW (minicar_fw_2026.ino の sequenceThrottle) が
     「後退パルス (= ブレーキ) → 車輪が止まるまで → 中立 100 ms → 後退」の順に出すので、ここでは
     負の指令を出し続けるだけでよい (ESC の作法は FW 任せ)。
  → デッドバンドの中点が throttle_neutral_us からずれていれば直す候補を出す。

書く値 (--write): control.yaml の cmd_arbiter.min_throttle_to_move (浮かせた空転の値。床では摩擦で
  もう少し要るので、余裕を足して書く: --margin)。throttle_neutral_us はずれが大きいときだけ hw_params.yaml に。

送り方は ROS 経由 (/actuator_cmd、既定) か --serial (bridge を止めて直結)。
安全: |throttle_norm| の上限 (--max-throttle 既定 0.3)、時間の上限 (--max-time)、終了と Ctrl-C でニュートラル。
"""

import argparse
import os
import sys
import time


sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc           # noqa: E402
import calib_math as cm             # noqa: E402


def wait_stop(act, timeout=4.0, v_th=0.03):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        time.sleep(0.25)
        if abs(act.wheel_speed(0.5)) < v_th:
            return True
    return False


def sweep(act, direction, step_us, max_delta_us, hold_s, v_th, log):
    """neutral から direction (+1/-1) へ step_us ずつ。戻り値: 動き始めた us (無ければ None)。"""
    p = act.p
    levels, speeds = [], []
    first = True
    for d in range(step_us, max_delta_us + 1, step_us):
        us = p.thr_neutral + direction * d
        act.set_us(steer_us=p.steer_center, thr_us=us)
        if act.thr_us != us:
            cc.info(f"  {us} us は上限 (--max-throttle) を超えるので止めます。")
            break
        # 前進の後の最初の後退は FW のブレーキ→中立の手順が入るので長めに待つ
        time.sleep(hold_s + (0.6 if (first and direction < 0) else 0.0))
        first = False
        v = act.wheel_speed(window=hold_s * 0.6)
        levels.append(us)
        speeds.append(v)
        log.append((direction, us, v))
        print(f"\r  {us} us (norm {p.thr_us_to_norm(us)[0]:+.3f}): 車輪速 {v:+.3f} m/s     ", end='', flush=True)
        st = cm.detect_start(levels, speeds, v_th)
        if st is not None:
            # 1 段ぶん続けて回っていることを見てから決める (detect_start の約束)
            if len(levels) >= 2 and abs(speeds[-1]) > v_th and abs(speeds[-2]) > v_th:
                print()
                return levels[-2]
    print()
    return cm.detect_start(levels, speeds, v_th)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--step-us', type=int, default=5)
    ap.add_argument('--max-delta-us', type=int, default=150, help='ニュートラルから最大何 us まで探すか')
    ap.add_argument('--hold', type=float, default=0.8, help='1 段の保持時間 [s]')
    ap.add_argument('--speed-th', type=float, default=0.05, help='「回った」とみなす車輪速 [m/s]')
    ap.add_argument('--margin', type=float, default=0.02, help='min_throttle_to_move に足す余裕 (norm)')
    ap.add_argument('--no-reverse', action='store_true', help='後退を測らない')
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--yes-lifted', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--assume-direction-ok', action='store_true', help=argparse.SUPPRESS)
    cc.add_actuator_args(ap, max_thr=0.4, max_time=120.0)
    args = ap.parse_args()

    cc.banner("スロットル・ESC の較正 (車輪を浮かせて)")
    print("""
  用意: 駆動輪を浮かせる。ESC の電源を入れ、初期化の音 (ピピッ) が終わってから。
        ESC が「ニュートラルを数秒受けてから動く」型なので、最初に 2 秒ニュートラルを送る。""")
    if not cc.confirm_wheels_lifted(args.yes_lifted):
        return 1
    ros = None if args.serial else cc.RosIO('throttle_calib')
    act = cc.make_actuator(args, ros)
    p = act.p
    max_d = min(args.max_delta_us, int(abs(p.thr_norm_to_us(args.max_throttle) - p.thr_neutral)))
    cc.info(f"今の値: neutral {p.thr_neutral} / max {p.thr_max} / min {p.thr_min} us。探す幅 ±{max_d} us")
    res = {'neutral_us': p.thr_neutral}
    log = []
    fwd = rev = None
    dir_ok = rev_ok = None
    try:
        act.neutral()
        time.sleep(2.0)
        v0 = act.wheel_speed(1.0)
        res['neutral_speed'] = v0
        cc.info(f"1. ニュートラル: 車輪速 {v0:+.3f} m/s")
        if abs(v0) > args.speed_th:
            cc.warn("ニュートラルで車輪が回っています。ESC のニュートラル設定 (ESC の較正手順) をやり直すか、"
                    "throttle_neutral_us を回らない値に。いったん中止します。")
            return 1

        cc.info("2. 前進の始まりを探す")
        fwd = sweep(act, +1, args.step_us, max_d, args.hold, args.speed_th, log)
        if fwd is None:
            cc.warn(f"+{max_d} us まで上げても回りません。ESC の電源・アーム・配線 (信号線の向き) と、"
                    "RPM センサ (vehicle_status.rpm_ok) を確認。")
        else:
            cc.info(f"   前進の始まり: {fwd} us (norm {p.thr_us_to_norm(fwd)[0]:+.3f})")
            act.set_us(thr_us=fwd + 2 * args.step_us)
            time.sleep(1.0)
            dir_ok = True if args.assume_direction_ok else cc.ask_yn("  3. いま車輪は **前進** の向きに回っていますか?")
            act.neutral()
            wait_stop(act)
            if not dir_ok:
                cc.warn("前進指令で車輪が後ろに回っている。FW の THROTTLE_REVERSED (minicar_fw_2026.ino) を反転して"
                        "書き込み直すか、ESC のハイポイント設定をやり直すこと。このまま走らせない。")
        if not args.no_reverse:
            cc.info("4. 後退の始まりを探す (FW がブレーキ→中立→後退の手順を入れる)")
            # 後退の前にいったん前進の記憶を作る (実走と同じ条件: 前進 → 後退)
            rev = sweep(act, -1, args.step_us, max_d, args.hold, args.speed_th, log)
            if rev is None:
                cc.warn(f"-{max_d} us まで下げても回りません。ESC が後退禁止 (ブレーキのみ) の設定かもしれない"
                        " (駐車の後退に要る)。ESC の設定 (Running Mode: Fwd/Rev/Brk) を確認。")
            else:
                cc.info(f"   後退の始まり: {rev} us (norm {p.thr_us_to_norm(rev)[0]:+.3f})")
                act.set_us(thr_us=rev - 2 * args.step_us)
                time.sleep(1.0)
                rev_ok = True if args.assume_direction_ok else cc.ask_yn("  いま車輪は **後退** の向きに回っていますか?")
                act.neutral()
                wait_stop(act)
    except KeyboardInterrupt:
        print("\n  中断")
    finally:
        act.close()
        if ros:
            ros.close()

    cc.banner("結果")
    res.update({'fwd_start_us': fwd, 'rev_start_us': rev, 'fwd_dir_ok': dir_ok, 'rev_dir_ok': rev_ok, 'log': log})
    upd_ctl, upd_hw = {}, {}
    if fwd is not None:
        n = p.thr_us_to_norm(fwd)[0]
        cc.info(f"前進の始まり {fwd} us = throttle_norm {n:.3f}")
        mt = round(n + args.margin, 3)
        cur = cc.get_yaml_params(cc.CONTROL_YAML, 'cmd_arbiter').get('min_throttle_to_move')
        cc.info(f"→ cmd_arbiter.min_throttle_to_move = {mt} (今 {cur}。浮かせた値 + 余裕 {args.margin}。"
                "床では摩擦で増えるので、低速で走って止まりがちならさらに上げる)")
        upd_ctl['min_throttle_to_move'] = mt
    if fwd is not None and rev is not None:
        mid = int(round((fwd + rev) / 2))
        cc.info(f"デッドバンド {rev}〜{fwd} us、中点 {mid} us (今の neutral {p.thr_neutral})")
        if abs(mid - p.thr_neutral) > 15:
            cc.warn(f"中点が neutral から {mid - p.thr_neutral:+d} us ずれている。ESC のニュートラル較正をやり直すのが本筋。"
                    " やり直せないときは throttle_neutral_us を中点に。")
            upd_hw['throttle_neutral_us'] = mid
    if dir_ok is False or rev_ok is False:
        cc.warn("向きが違うので書き込みません。")
        args.write = False
    cc.save_session('throttle_calib', res)
    if upd_ctl:
        cc.update_yaml_keys(cc.CONTROL_YAML, upd_ctl, section='cmd_arbiter', write=args.write)
    if upd_hw:
        cc.update_yaml_keys(cc.HW_PARAMS, upd_hw, section='arduino_bridge', write=args.write)
    if args.write and (upd_ctl or upd_hw):
        cc.restart_note(['cmd_arbiter'] + (['arduino_bridge'] if upd_hw else []))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main() or 0)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        sys.exit(130)
