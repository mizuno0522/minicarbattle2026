#!/usr/bin/env python3
"""
lap_counter の周回判定 (ルート進捗 C / 旋回量 A) を、メッセージを直接渡して確かめる。

  source install/setup.bash && python3 src/minicar_localization/scripts/test_lap_counter.py

2026-09-28 のゴースト対戦 (sim) で見つけた数え違いを再現する:
  - 押された後にその場で 1 回転すると、旋回量では 1 周を取りこぼす
  - ちょうどラインで数えると、減速・停止がラインの手前で終わる
"""
import math, sys, os
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from minicar_msgs.msg import PlanStatus
import importlib.util
TARGET = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'lap_counter.py')
spec = importlib.util.spec_from_file_location('lap_counter', TARGET); lc = importlib.util.module_from_spec(spec); spec.loader.exec_module(lc)
rclpy.init()
FAILS = []
def check(c, label, d=''):
    print(f"[{'OK  ' if c else 'FAIL'}] {label} {'' if c else d}"); c or FAILS.append(label)

class Clock:
    t = 0.0
def mk():
    n = lc.LapCounter()
    n.get_clock = lambda: type('C', (), {'now': staticmethod(lambda: type('T', (), {'nanoseconds': int(Clock.t * 1e9), '__sub__': lambda a, b: type('D', (), {'nanoseconds': a.nanoseconds - b.nanoseconds})()})())})()
    n.lap_length = 26.0
    n.cb_enable(Bool(data=True))
    return n
def odom(yaw):
    m = Odometry(); m.pose.pose.orientation.z = math.sin(yaw / 2); m.pose.pose.orientation.w = math.cos(yaw / 2); return m
def route(q, valid=True):
    m = PlanStatus(); m.valid = valid; m.cost = float(q % 1.0); return m

def drive(n, segs, dt=0.05, L=26.0):
    """segs: [(進捗の変化 [周], ヨーの変化 [rad], 秒)]。距離は |進捗| から。"""
    q = n._q; yaw = n._yaw
    for dq, dyaw, secs in segs:
        k = max(1, int(secs / dt))
        for _ in range(k):
            Clock.t += dt; q += dq / k; yaw += dyaw / k
            n.distance += abs(dq / k) * L
            n.cb_route(route(q)); n.cb_odom(odom(yaw))
    n._q = q; n._yaw = yaw

# 1) 普通に 3 周: 3 回数える
Clock.t = 0.0; n = mk(); n._q = 0.005; n._yaw = 0.0
drive(n, [(1.0, 2 * math.pi, 13.0)] * 3)
check(n.lap_count == 2, 'ちょうどラインでは最終周をまだ数えない (越えてから)', n.lap_count)
drive(n, [(0.03, 0.06 * math.pi, 0.4)])
check(n.lap_count == 3, '普通に 3 周で 3 周', n.lap_count)
# 2) 1 周目の途中でその場で時計回りに 1 回転 (旋回量 A なら取りこぼす)
Clock.t = 0.0; n = mk(); n._q = 0.005; n._yaw = 0.0
drive(n, [(0.4, 0.8 * math.pi, 5.0), (0.0, -2 * math.pi, 3.0), (0.6, 1.2 * math.pi, 8.0), (1.03, 2.06 * math.pi, 13.4)])
check(n.lap_count == 2, 'その場で 1 回転しても 2 周を 2 周と数える', n.lap_count)
# 3) 逆走したぶんは引く: 0.8 進んで 0.3 戻り 0.5 進む → まだ 1 周に届かない
Clock.t = 0.0; n = mk(); n._q = 0.005; n._yaw = 0.0
drive(n, [(0.8, 1.6 * math.pi, 10.0), (-0.3, 0.0, 4.0), (0.45, 0.9 * math.pi, 6.0)])
check(n.lap_count == 0, '逆走したぶんは引く (正味 0.95 周では数えない)', n.lap_count)
drive(n, [(0.1, 0.2 * math.pi, 2.0)])
check(n.lap_count == 1, '正味 1 周を越えたら数える', n.lap_count)
# 4) スタート位置がラインより 3.8 m 先: 最初の周は 22 m でラインを越えて数える
Clock.t = 0.0; n = mk(); n._q = 3.8 / 26.0; n._yaw = 0.0
drive(n, [(1.0 - 3.8 / 26.0 + 0.03, 1.75 * math.pi, 11.3)])
check(n.lap_count == 1, 'ラインの先から出ても、ライン通過で 1 周', n.lap_count)
# 5) ラインの少し手前から出る: 直後の通過は数えない
Clock.t = 0.0; n = mk(); n._q = 0.99; n._yaw = 0.0
drive(n, [(0.05, 0.0, 1.0), (0.5, math.pi, 6.0)])
check(n.lap_count == 0, 'ラインの手前から出た直後の通過は数えない', n.lap_count)
# 6) ルートが一度も来なければ従来どおり旋回量で数える
Clock.t = 0.0; n = mk(); yaw = 0.0
for i in range(int(13.0 / 0.05)):
    Clock.t += 0.05; yaw += 2 * math.pi / 260; n.distance += 26.0 / 260; n.cb_odom(odom(yaw))
check(n.lap_count == 1, 'ルートが無ければ旋回量で数える (従来)', n.lap_count)
print(f"\n=== {'全件成功' if not FAILS else str(len(FAILS)) + ' 件失敗'} ===")
sys.exit(1 if FAILS else 0)
