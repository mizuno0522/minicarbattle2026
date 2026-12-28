#!/usr/bin/env python3
"""後輪の白い帯を赤外線センサが正しく数えているかを確かめる (組み立てた直後)。モーターは動かさない。

  turn   後輪を手で 1 回転させる → ちょうど帯の本数なら合格 (3 回くり返す)
  still  触らずに待つ → 0 本なら合格 (帯の境目で止まると、振動で数え続けることがある)
  spin   後輪を速く回す → 1 秒あたりの本数の最高を出す (3 m/s = 約 100 本/秒)

arduino_bridge が動いていること (生の本数の合計 /sensors/wheel_pulses を読む)。
"""
import argparse
import sys
import threading
import time

import rclpy
from std_msgs.msg import UInt32


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['turn', 'still', 'spin'])
    ap.add_argument('--bands', type=int, default=6, help='帯の本数')
    ap.add_argument('--runs', type=int, default=3, help='turn: くり返す回数')
    ap.add_argument('--seconds', type=float, default=20.0, help='still / spin: 見る時間')
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('rear_band_check')
    hist = []                                   # (時刻, 合計)
    node.create_subscription(UInt32, '/sensors/wheel_pulses', lambda m: hist.append((time.monotonic(), m.data)), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    t0 = time.monotonic()
    while not hist and time.monotonic() - t0 < 5.0:
        time.sleep(0.05)
    if not hist:
        print('★ /sensors/wheel_pulses が来ない。arduino_bridge が動いているか、Nano がつながっているかを確かめる')
        return 1

    if a.mode == 'turn':
        ok = 0
        for i in range(a.runs):
            input(f'[{i + 1}/{a.runs}] タイヤに目印を付けて Enter → 1 回転させて目印を戻す ')
            n0 = hist[-1][1]
            input('  戻したら Enter ')
            time.sleep(0.2)
            n = hist[-1][1] - n0
            ok += n == a.bands
            why = '合格' if n == a.bands else ('多い: 溝や影を余分に数えている' if n > a.bands else '少ない: 距離・つまみ・帯の濃さを見直す')
            print(f'  {n} 本 ({a.bands} 本のはず) … {why}')
        print(f'{ok}/{a.runs} 回 合格')
        return 0 if ok == a.runs else 1

    n0, t0, i0 = hist[-1][1], time.monotonic(), len(hist) - 1
    print(f'{a.seconds:.0f} 秒 ' + ('触らずに待つ' if a.mode == 'still' else '後輪を速く回す'))
    time.sleep(a.seconds)
    n = hist[-1][1] - n0
    if a.mode == 'still':
        print(f'{n} 本 … ' + ('合格' if n == 0 else '止まっているのに数えている (帯の境目か、強い光)。車輪を少し回してやり直す'))
        return 0 if n == 0 else 1
    best, h = 0.0, hist[i0:]
    j = 0
    for i in range(len(h)):                     # 約 0.5 秒の幅でいちばん多い所
        while h[i][0] - h[j][0] > 0.5:
            j += 1
        if h[i][0] - h[j][0] > 0.3:
            best = max(best, (h[i][1] - h[j][1]) / (h[i][0] - h[j][0]))
    print(f'合計 {n} 本 ({n / a.bands:.1f} 回転)、最高 {best:.0f} 本/秒 (1 本 30 mm なら {best * 0.03:.1f} m/s)')
    print('数え落としは、1 回転ごとの目印の回数と、合計 ÷ 帯の本数 を比べて見る')
    return 0


if __name__ == '__main__':
    sys.exit(main())
