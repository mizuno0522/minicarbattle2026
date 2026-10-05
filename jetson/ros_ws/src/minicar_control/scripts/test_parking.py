#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
駐車 (parking_controller) の後退を、簡単な車両モデル (後軸の自転車モデル・枠の奥の壁 y 0) で通す単体テスト。

3 台戦 (2026-10-04、valI 008 の青) で、後退の S 字の前半で向きが 73 度まで回り、後軸 (2.89, 0.23)・向き 26 度で
後ろの角が奥の壁に着いた。「終点の近く」でないので他の車にふさがれたとみなして止まって待つのを 40 s くり返し、
駐車タイムアウトになった。その姿勢から、前へ出て向きを直して (FIX) やり直せるかを見る。

ROS のメッセージ型を使うので、ワークスペースを source してから実行する:
  source install/setup.bash && python3 src/minicar_control/scripts/test_parking.py
"""

import math
import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import controller_base  # noqa: E402

controller_base.ControllerBase.__init__ = lambda self, *a, **k: None   # ノードを作らない
import parking_controller as pc  # noqa: E402

DT = 1.0 / 30.0


class Clock:
    t = 0.0

    def now(self):
        return types.SimpleNamespace(nanoseconds=int(self.t * 1e9))


CLK = Clock()
LOG = []


class Log:
    def info(self, m):
        LOG.append(m)
    warn = error = info


def make(params=None):
    c = pc.ParkingController.__new__(pc.ParkingController)
    p = {}
    c.declare_parameter = lambda n, v: p.setdefault(n, (params or {}).get(n, v))
    c.get_parameter = lambda n: types.SimpleNamespace(value=p[n])
    c.create_subscription = c.create_publisher = c.create_timer = \
        lambda *a, **k: types.SimpleNamespace(publish=lambda m: None)
    c.get_logger = lambda: Log()
    c.get_clock = lambda: CLK
    pc.ParkingController.__init__(c)
    return c


def body_min_y(x, y, yaw):
    """車体 (後軸から前 0.32・後ろ 0.15、幅 0.22) の四隅の最も小さい y。"""
    cs, sn = math.cos(yaw), math.sin(yaw)
    return min(y + dx * sn + dy * cs for dx in (-0.15, 0.32) for dy in (-0.11, 0.11))


def drive(c, x, y, yaw, v, t_max=50.0):
    """駐車が終わるまで回す。奥の壁 (y 0) に車体が触れる動きは止める。駐車完了なら True と最後の姿勢。"""
    while CLK.t < t_max and c.state != pc.ST_DONE:
        c.pose = (x, y, yaw)
        c.speed = v
        cmd = c.compute()
        vt = getattr(cmd, 'speed_mps', 0.0) or 0.0
        st = getattr(cmd, 'steer_norm', 0.0) or 0.0
        v += max(-2.0 * DT, min(2.0 * DT, vt - v))
        nx, ny = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT
        nyaw = yaw + v / c.L * math.tan(st / c.steer_scale) * DT
        if body_min_y(nx, ny, nyaw) < 0.0:
            v = 0.0
        else:
            x, y, yaw = nx, ny, nyaw
        CLK.t += DT
    return any('駐車完了' in m for m in LOG), (x, y, yaw)


def start(slot=1, params=None):
    CLK.t = 0.0
    LOG.clear()
    c = make(params)
    c.slot = slot
    return c


def t_normal():
    """L1 から引き継いで、P1〜P3 に駐車を終える (終点の後軸 x ±0.05・y 0.26 ±0.05・向き ±12 度)。"""
    for slot in (1, 2, 3):
        c = start(slot)
        x0 = c._x_stop() - 1.5
        c.pose = (x0, 1.20, 0.0)
        c.on_activate()
        ok, (x, y, yaw) = drive(c, x0, 1.20, 0.0, 0.8)
        if not ok:
            return False, f'P{slot} が完了しない ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} 度)'
        if abs(x - c._x_end()) > 0.05 or abs(y - c.end_y) > 0.05 or abs(math.degrees(yaw)) > 12:
            return False, f'P{slot} の止まった位置がずれた ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} 度)'
        if any('FIX' in m for m in LOG):
            return False, f'P{slot} の通常の駐車で FIX に入った'
    return True, ''


def t_fix_from_jammed():
    """向きが崩れて奥の壁に着いた姿勢から、前へ出て直して駐車を終える。直さない版はタイムアウトになる (再現の確認)。"""
    pose = (3.0, 0.35, math.radians(60))
    c = start(1, {'fix_after': 10 ** 6, 'fix_yaw_rad': 99.0})
    c.pose = pose
    c.on_activate()
    c._goto(pc.ST_REVERSE)
    ok, end = drive(c, *pose, 0.0)
    if ok:
        return False, f'直さない版でも完了した (再現になっていない) {end}'
    c = start(1)
    c.pose = pose
    c.on_activate()
    c._goto(pc.ST_REVERSE)
    ok, (x, y, yaw) = drive(c, *pose, 0.0)
    if not ok:
        return False, f'直す版が完了しない ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} 度)'
    if not any('前へ出て向きを直す' in m for m in LOG):
        return False, 'FIX に入らずに完了した'
    if CLK.t > 15.0:
        return False, f'完了まで {CLK.t:.1f} s かかった'
    return True, ''


def t_fix_blocked_front():
    """前が近い (他の車) ときは前へ出ない (止まって待つ)。"""
    pose = (3.0, 0.35, math.radians(60))
    c = start(1)
    c.pose = pose
    c.front = 0.2
    c.on_activate()
    c._goto(pc.ST_REVERSE)
    drive(c, *pose, 0.0, t_max=8.0)
    if any('前へ出て向きを直す' in m for m in LOG):
        return False, '前が 0.2 m なのに前へ出た'
    return True, ''


def t_front_wait_has_limit():
    """前の超音波が 0.9 m のまま変わらなくても (斜め前の車・仕切りを拾ったまま)、待ち続けずに駐車を終える。"""
    c = start(1)
    x0 = c._x_stop() - 1.5
    c.pose = (x0, 1.20, 0.0)
    c.front = 0.9
    c.on_activate()
    ok, (x, y, yaw) = drive(c, x0, 1.20, 0.0, 0.0)
    if not ok:
        return False, f'前 0.9 m のまま完了しない ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} 度)'
    if not any('待っても空かない' in m for m in LOG):
        return False, '待ちの上限の記録が出ていない'
    return True, ''


def t_front_close_still_waits():
    """前が 0.30 m (front_creep_stop より近い) なら、上限を過ぎても前へは進まない (近すぎるときに下がって空けるのは従来どおり)。"""
    c = start(1)
    x0 = c._x_stop() - 1.5
    c.pose = (x0, 1.20, 0.0)
    c.front = 0.30
    c.on_activate()
    _, (x, y, yaw) = drive(c, x0, 1.20, 0.0, 0.0, t_max=15.0)
    if x - x0 > 0.05:
        return False, f'前 0.30 m なのに前へ {x - x0:.2f} m 進んだ'
    return True, ''


def scenario(name, fn):
    try:
        ok, detail = fn()
    except Exception as e:  # noqa: BLE001
        ok, detail = False, f'例外: {e!r}'
    print(f"[{'OK  ' if ok else 'FAIL'}] {name}" + ('' if ok else f'\n         {detail}'))
    return ok


def main():
    results = [
        scenario('L1 から P1〜P3 に駐車を終える', t_normal),
        scenario('向きが崩れて奥の壁に着いたら、前へ出て直して駐車を終える', t_fix_from_jammed),
        scenario('前が近いときは前へ出ない', t_fix_blocked_front),
        scenario('前の超音波が近いままでも待ち続けず駐車を終える', t_front_wait_has_limit),
        scenario('前がとても近いときは上限を過ぎても進まない', t_front_close_still_waits),
    ]
    passed = sum(results)
    print(f'\n=== {passed}/{len(results)} 件成功 ===')
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
