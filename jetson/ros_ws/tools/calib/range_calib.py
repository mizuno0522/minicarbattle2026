#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ToF (VL53L0X x4) と超音波 (HC-SR04 x2) の読みを数値化する。手順書 0b. の ToF / 超音波。

実機で「不安定」と言われているので、ずれ (オフセット) だけでなく 不安定さ を数で出す:
  - ばらつき (sd、MAD)、外れ (|読み - 真| > max(5 cm, 15 %)) の割合
  - 途切れ: 読めない値 (FW は 0xFFFF → arduino_bridge が +inf で出す) の割合と最長の連続、更新の途切れ
  - 誤検出: 前に何も無いのに有限の値が出る割合 (--open の試験)
  - /vehicle_status の *_ok が落ちた割合

サブコマンド:
  measure (既定)  センサごとに、既知の距離 (既定 0.2 / 0.5 / 1.0 m) に板 (白っぽい平らな板、30 cm 角以上) を置いて記録
  live            全センサの読みと途切れを流しっぱなしで表示 (配線を揺すって不安定さを探す)

距離の測り方 (--ref):
  face      (既定) センサの前面から板まで。読みのオフセット = 素子のずれ。書く値は無い。
  base_link 車体中心からセンサの向きに板まで。オフセット = 取付位置 → hw_params.yaml の
            tof_side_offset_m / sonar_forward_offset_m / sonar_rear_offset_m (--write)。
            ※ 今のコード (arduino_bridge・sensor_fusion) はこの 3 つを使っていない (読みを車体中心から
              測った距離として格子に置く = 壁を取付距離ぶん近くに見る安全側の誤り)。値を揃えておくだけ。
"""

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc           # noqa: E402
import calib_math as cm             # noqa: E402

SENSORS = {
    # 名前: (トピック, 最大距離 [m] (bridge の max_range), 期待の更新 [Hz], status のフラグ)
    'tof_left': ('/sensors/tof_left', 1.30, 25.0, 'tof_left_ok'),
    'tof_right': ('/sensors/tof_right', 1.30, 25.0, 'tof_right_ok'),
    'tof_fl': ('/sensors/tof_fl', 2.00, 25.0, 'tof_fl_ok'),
    'tof_fr': ('/sensors/tof_fr', 2.00, 25.0, 'tof_fr_ok'),
    'sonar_front': ('/sensors/sonar_front', 4.00, 12.5, 'sonar_ok'),
    'sonar_rear': ('/sensors/sonar_rear', 4.00, 12.5, 'sonar_rear_ok'),
}
WHERE = {'tof_left': '左横', 'tof_right': '右横', 'tof_fl': '左前 45 度', 'tof_fr': '右前 45 度',
         'sonar_front': '正面', 'sonar_rear': '真後ろ'}


def start(names):
    from sensor_msgs.msg import Range
    from minicar_msgs.msg import VehicleStatus
    ros = cc.RosIO('range_calib')
    rec = cc.Recorder(ros)
    for n in names:
        rec.add(n, SENSORS[n][0], Range, lambda m: (m.range,))
    flags = [SENSORS[n][3] for n in names]
    rec.add('status', '/vehicle_status', VehicleStatus,
            lambda m: tuple(1.0 if getattr(m, f) else 0.0 for f in flags))
    miss = rec.wait(names, 4.0)
    for n in miss:
        cc.warn(f"{n} ({SENSORS[n][0]}) が届きません。ranges_off で外していないか、配線・FW (status の *_ok)。")
    return ros, rec, flags


def fmt(st):
    if not st or st.get('n', 0) == 0:
        return 'データなし'
    s = f"n {st['n']:4d}  {st.get('rate_hz', float('nan')):5.1f} Hz  途切れ {st['dropout_pct']:5.1f} %"
    if 'median_m' in st:
        s += f"  中央値 {st['median_m']:.3f}  sd {st['sd_m'] * 1000:5.1f} mm"
    if 'offset_m' in st:
        s += f"  ずれ {st['offset_m'] * 1000:+6.1f} mm  外れ {st['outlier_pct']:4.1f} %"
    if 'false_pct' in st:
        s += f"  誤検出 {st['false_pct']:4.1f} %"
    return s


def cmd_measure(args):
    names = args.sensors.split(',')
    dists = [float(v) for v in args.distances.split(',')]
    cc.banner("ToF・超音波の読み (measure)")
    print(f"""
  板: 白っぽい平らな板 (30 cm 角以上。超音波は広がるので大きめ)。センサの向きに直角に立てる。
  距離: {'センサの前面から' if args.ref == 'face' else '車体中心 (base_link) からセンサの向きに'}板まで。
  各 {args.seconds:.0f} 秒。センサ {names}、距離 {dists} m{'、最後に何も置かない試験' if args.open else ''}。
  周りの壁・人がビームに入らないよう、1.5 m 以内を空けておく (超音波は約 15 度に広がる)。""")
    ros, rec, flags = start(names)
    table = {n: [] for n in names}
    try:
        for n in names:
            mx = SENSORS[n][1]
            for d in dists + (['open'] if args.open else []):
                if d != 'open' and d > mx:
                    cc.info(f"{n}: {d} m は最大距離 {mx} m を超えるので飛ばす")
                    continue
                if d == 'open':
                    cc.wait_enter(f"\n  [{n} / {WHERE[n]}] 板をどけて、{mx} m 先まで何も無い状態にしたら")
                else:
                    cc.wait_enter(f"\n  [{n} / {WHERE[n]}] 板を {d:.2f} m に置いたら")
                rec.clear()
                t0 = time.monotonic()
                time.sleep(args.seconds)
                a = rec.array(n, t0=t0)
                stt = rec.array('status', t0=t0)
                if len(a) == 0:
                    cc.warn("データなし")
                    continue
                true = None if d == 'open' else d
                st = cm.range_stats(a[:, 0], a[:, 1], true_m=true, max_range=mx, expected_hz=SENSORS[n][2])
                if len(stt):
                    st['status_ok_pct'] = 100.0 * float(np.mean(stt[:, 1 + names.index(n)]))
                st['dist'] = d
                table[n].append(st)
                print(f"  {fmt(st)}" + (f"  ok {st['status_ok_pct']:.0f} %" if 'status_ok_pct' in st else ''))
    except KeyboardInterrupt:
        print("\n  中断")
    finally:
        ros.close()

    cc.banner("結果")
    upd = {}
    summary = {}
    for n in names:
        rows = [s for s in table[n] if s.get('dist') != 'open' and 'median_m' in s]
        op = [s for s in table[n] if s.get('dist') == 'open']
        if not rows and not op:
            continue
        print(f"\n  {n} ({WHERE[n]})")
        for s in table[n]:
            print(f"    {str(s['dist']):>5s} m: {fmt(s)}")
        summ = {}
        if len(rows) >= 2:
            a, b, rms = cm.linear_fit([s['dist'] for s in rows], [s['median_m'] for s in rows])
            summ.update({'scale': a, 'offset_m': b, 'fit_rms_m': rms})
            print(f"    読み = {a:.3f} × 距離 {b * 1000:+.0f} mm (当てはまり rms {rms * 1000:.0f} mm)")
            if abs(a - 1) > 0.05:
                cc.warn(f"    縮尺が {a:.3f} (5 % 超)。板の向き・反射 (黒い板・斜め) を確かめる。")
        elif rows:
            summ['offset_m'] = rows[0]['offset_m']
        bad = max([s.get('bad_pct', 0.0) for s in rows] + [0.0])
        drop = max([s.get('dropout_pct', 0.0) for s in rows] + [0.0])
        fls = max([s.get('false_pct', 0.0) for s in op] + [0.0])
        summ.update({'worst_bad_pct': bad, 'worst_dropout_pct': drop, 'false_pct': fls})
        steady_off = [s for s in rows if s.get('mad_m', 1) < 0.02 and s.get('dropout_pct', 100) < 5
                      and abs(s.get('offset_m', 0)) > max(0.05, 0.15 * s['dist'])]
        if steady_off:
            cc.warn(f"    読みは安定しているのに距離が合わない ({', '.join(str(s['dist']) for s in steady_off)} m)。"
                    " 板ではなく別の物 (壁・床・車体) を見ているか、距離の測り方 (--ref) の取り違え。")
        elif bad > 5:
            cc.warn(f"    不安定: 外れ + 途切れ が最悪 {bad:.0f} %。配線 (I2C・XSHUT・5V)、取付のがたつき、"
                    "ToF なら周りの光 (屋外光・ステージライト) を疑う。")
        if fls > 1:
            cc.warn(f"    誤検出 {fls:.0f} %: 何も無いのに近くに何かあると返す (床・車体の映り込み・クロストーク)。"
                    " 取付の角度 (やや上向き) を見直す。直らなければ hw_params の ranges_off で外すのも手"
                    " (sim の 3 台戦では前の超音波と ToF を外しても得点は落ちなかった。後ろの超音波は駐車に要る)。")
        summary[n] = summ
        if args.ref == 'base_link' and 'offset_m' in summ:
            # 読み = 距離 - 取付 → 取付 = -(オフセット)
            mount = -summ['offset_m']
            summ['mount_m'] = mount
            print(f"    取付位置の推定: 車体中心からセンサ前面まで {mount:.3f} m")
    if args.ref == 'base_link':
        tl = [summary[n]['mount_m'] for n in ('tof_left', 'tof_right') if n in summary and 'mount_m' in summary[n]]
        if tl:
            upd['tof_side_offset_m'] = round(float(np.mean(tl)), 3)
        if 'sonar_front' in summary and 'mount_m' in summary['sonar_front']:
            upd['sonar_forward_offset_m'] = round(summary['sonar_front']['mount_m'], 3)
        if 'sonar_rear' in summary and 'mount_m' in summary['sonar_rear']:
            upd['sonar_rear_offset_m'] = round(-summary['sonar_rear']['mount_m'], 3)
    cc.save_session('range_calib', {'table': table, 'summary': summary, 'ref': args.ref})
    if upd:
        cc.update_yaml_keys(cc.HW_PARAMS, upd, section='arduino_bridge', write=args.write)
        cc.info("(今のコードはこの 3 つを読んでいない。揃えておくだけ)")
    elif args.ref == 'face':
        cc.info("書く値なし (--ref face)。ずれ・不安定さは記録 (~/calib_logs) を見て取付・配線の判断に使う。")
    return 0


def cmd_live(args):
    names = args.sensors.split(',')
    cc.banner("ToF・超音波のライブ表示 (Ctrl-C で終わる)")
    ros, rec, flags = start(names)
    try:
        while True:
            time.sleep(1.0)
            now = time.monotonic()
            lines = []
            for n in names:
                a = rec.array(n, t0=now - args.window)
                if len(a) == 0:
                    lines.append(f"  {n:12s} データなし")
                    continue
                st = cm.range_stats(a[:, 0], a[:, 1], max_range=SENSORS[n][1], expected_hz=SENSORS[n][2])
                med = f"{st['median_m']:.3f}" if 'median_m' in st else '  inf'
                sd = f"{st['sd_m'] * 1000:5.1f}" if 'sd_m' in st else '    -'
                lines.append(f"  {n:12s} {med} m  sd {sd} mm  {st.get('rate_hz', 0):5.1f} Hz  "
                             f"途切れ {st['dropout_pct']:5.1f} %  最大の空き {st.get('max_gap_s', 0) * 1000:4.0f} ms")
            rec.clear()
            print(f"\n--- 直近 {args.window:.0f} 秒 ---\n" + '\n'.join(lines), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        ros.close()
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd')
    m = sub.add_parser('measure', help='既知の距離で記録')
    m.add_argument('--sensors', default=','.join(SENSORS))
    m.add_argument('--distances', default='0.2,0.5,1.0')
    m.add_argument('--seconds', type=float, default=5.0)
    m.add_argument('--open', action='store_true', help='何も置かない試験 (誤検出) もやる')
    m.add_argument('--ref', choices=['face', 'base_link'], default='face')
    m.add_argument('--write', action='store_true')
    lv = sub.add_parser('live', help='ライブ表示')
    lv.add_argument('--sensors', default=','.join(SENSORS))
    lv.add_argument('--window', type=float, default=3.0)
    args = ap.parse_args()
    if args.cmd is None:
        args = ap.parse_args(['measure'] + sys.argv[1:])
    return cmd_measure(args) if args.cmd == 'measure' else cmd_live(args)


if __name__ == '__main__':
    try:
        sys.exit(main() or 0)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        sys.exit(130)
