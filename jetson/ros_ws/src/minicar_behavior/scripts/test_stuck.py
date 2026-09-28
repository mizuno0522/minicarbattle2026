#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
スタック判定 (BTContext.update_stuck) と脱出の枝を、本物の BTContext とツリーで通す単体テスト。

test_tree.py は ctx.stuck を手で立てる偽の文脈で分岐だけを見るので、
「脱出を始めた結果、判定の入力 (指令速度・実速度・IMU) が変わり、判定が解ける」
という帰還を試せない。ゴースト B3 (2026-09-28) では、これで脱出が 0.1 s で
打ち切られ、後退に入れないまま壁際で 45 回の自動復帰をくり返した。

ROS のメッセージ型を使うので、ワークスペースを source してから実行する:
  source install/setup.bash && python3 src/minicar_behavior/scripts/test_stuck.py
"""

import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import py_trees  # noqa: E402

from minicar_msgs.msg import RaceStatus, FusionState, DriveCommand  # noqa: E402

import bt_context  # noqa: E402
from race_tree import build_tree  # noqa: E402


DT = 0.05   # BT 20 Hz


class Clock:
    t = 100.0

    @classmethod
    def monotonic(cls):
        return cls.t


class _Param:
    def __init__(self, v):
        self.value = v


class _Pub:
    def publish(self, msg):
        pass


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, s):
        self.lines.append(s)

    warn = warning = error = info


class FakeNode:
    def __init__(self):
        self._p = {}
        self.logger = _Logger()

    def declare_parameter(self, name, value):
        self._p[name] = value

    def get_parameter(self, name):
        return _Param(self._p[name])

    def create_publisher(self, *a, **k):
        return _Pub()

    def create_subscription(self, *a, **k):
        return None

    def get_logger(self):
        return self.logger

    def get_clock(self):
        # stamp が 0 のメッセージは鮮度判定を素通りするので、ここは 0 で足りる
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            nanoseconds=0, to_msg=lambda: DriveCommand().header.stamp))


class Sim:
    """ctx と tree を 20 Hz で回す。車の状態 (速度・位置・IMU) はテストが決める。"""

    def __init__(self):
        bt_context.time = Clock          # 時計を差し替える
        Clock.t = 100.0
        self.node = FakeNode()
        self.ctx = bt_context.BTContext(self.node)
        c = self.ctx
        c.run = True
        c.race = types.SimpleNamespace(phase=RaceStatus.PHASE_RACING,
                                       mode=RaceStatus.MODE_QUALIFY)
        c.fusion = types.SimpleNamespace(range_sources=3)
        c.mppi_health = True
        root = build_tree(c, {'use_mppi': True, 'use_planner': True})
        self.tree = py_trees.trees.BehaviourTree(root)
        self.tree.setup(timeout=1.0)
        self.x = 0.0
        self.v = 0.0
        self.log = []

    def step(self, v, cmd, imu=0.0, done=False):
        """1 ティック進める。v: 実速度, cmd: /arbiter/speed_target, imu: この間の |a_xy| の最大値"""
        c = self.ctx
        Clock.t += DT
        now = Clock.t
        c.fusion_time = now
        c.mppi_health_time = now
        self.x += v * DT
        c.speed = v
        c._speed_hist.append((now, abs(v)))
        c.pos = (self.x, 0.0)
        c._pos_hist.append((now, self.x, 0.0))
        c.commanded_speed = cmd
        c._imu_peak = max(c._imu_peak, imu)
        if done:
            c.recovery_done = True
        c.update_stuck()
        c.begin_tick()
        self.tree.tick()
        c.end_tick()
        self.log.append(c.active_controller)
        return c.active_controller


def recovery_profile(sim, n_preset=3, n_back=11, n_turn=14, n_verify=8):
    """
    脱出コントローラが実際に出す指令と、それに従った車の速度で回す。
    PRESET (停止・舵だけ) → BACK (-0.45 m/s) → TURN (+0.55) → VERIFY (+0.15) → 完了。
    各段で脱出の枝が選ばれ続けたかを返す (途中で外れたら False)。
    """
    phases = [(n_preset, 0.0, 0.0), (n_back, -0.45, -0.40),
              (n_turn, 0.55, 0.50), (n_verify, 0.15, 0.20)]
    for n, cmd, v in phases:
        for _ in range(n):
            if sim.step(v, cmd) != 'recovery':
                return False
    sim.step(0.2, 0.15, done=True)      # 完了を通知したティック (まだ recovery)
    return True


def scenario(name, fn):
    try:
        ok, detail = fn()
    except Exception as e:  # noqa: BLE001
        ok, detail = False, f'例外: {e!r}'
    print(f"[{'OK  ' if ok else 'FAIL'}] {name}" + ('' if ok else f'\n         {detail}'))
    return ok


def run_up(sim, secs=3.0, v=2.0):
    for _ in range(int(secs / DT)):
        sim.step(v, v)


# ---------------------------------------------------------------------
def t_collision_runs_to_end():
    """IMU の衝撃で脱出に入ったら、脱出コントローラが完了を返すまで脱出を続ける。"""
    sim = Sim()
    run_up(sim)
    first = sim.step(1.5, 2.0, imu=30.0)
    if first != 'recovery':
        return False, f'衝撃のティックで脱出に入らない ({first!r})'
    ok = recovery_profile(sim)
    return ok, f'脱出の途中で外れた: 最後の 20 ティック {sim.log[-20:]}'


def t_no_wheel_motion_runs_to_end():
    """「指令あり・車輪が回らない」で入った脱出が、PRESET (指令 0) で解けない。"""
    sim = Sim()
    run_up(sim)
    for _ in range(int(1.9 / DT)):      # 壁に押し付けて止まった: 指令 1.0・実速度 0 (判定Dの 2.0 s より前に A が立つ)
        a = sim.step(0.0, 1.0)
        if a == 'recovery':
            break
    if a != 'recovery':
        return False, f'no_wheel_motion で脱出に入らない ({sim.ctx.stuck_reason!r})'
    ok = recovery_profile(sim, n_preset=2)
    return ok, f'脱出の途中で外れた ({sim.ctx.stuck_reason}): {sim.log[-20:]}'


def t_deadlock_runs_to_end():
    """「指令 0・実速度 0」の膠着で入った脱出が、後退で速度が出た瞬間に解けない。"""
    sim = Sim()
    run_up(sim)
    for _ in range(int(2.6 / DT)):
        a = sim.step(0.0, 0.0)
        if a == 'recovery':
            break
    if a != 'recovery':
        return False, f'deadlock で脱出に入らない ({sim.ctx.stuck_reason!r})'
    ok = recovery_profile(sim, n_preset=2)
    return ok, f'脱出の途中で外れた ({sim.ctx.stuck_reason}): {sim.log[-20:]}'


def t_back_to_drive_after_done():
    """完了後は通常走行 (MPPI) に戻り、衝突の再発火は cooldown の間だけ抑える。"""
    sim = Sim()
    run_up(sim)
    sim.step(1.5, 2.0, imu=30.0)
    recovery_profile(sim)
    a = sim.step(1.0, 1.0)
    if a != 'mppi':
        return False, f'完了後に通常走行へ戻らない ({a!r})'
    a = sim.step(1.5, 1.5, imu=30.0)       # cooldown 中の衝撃は無視
    if a != 'mppi':
        return False, f'cooldown 中の衝撃で再び脱出に入った ({a!r})'
    for _ in range(int(2.2 / DT)):
        sim.step(1.5, 1.5)
    a = sim.step(1.5, 1.5, imu=30.0)       # cooldown 後は拾う
    return a == 'recovery', f'cooldown 後の衝撃で脱出に入らない ({a!r})'


def t_latch_has_limit():
    """脱出コントローラが完了を返さない (落ちた等) ときも、脱出に閉じ込められない。"""
    sim = Sim()
    run_up(sim)
    sim.step(1.5, 2.0, imu=30.0)
    for _ in range(int(10.0 / DT)):
        a = sim.step(0.3, 0.3)
        if a != 'recovery':
            break
    return a == 'mppi', f'10 s たっても脱出のまま ({a!r})'


def t_stop_releases():
    """脱出中に /run が落ちたら停止に移り、再スタートで脱出を引きずらない。"""
    sim = Sim()
    run_up(sim)
    sim.step(1.5, 2.0, imu=30.0)
    sim.step(0.0, 0.0)
    sim.ctx.run = False
    sim.step(0.0, 0.0)
    sim.step(0.0, 0.0)
    if sim.ctx.stuck:
        return False, '/run が落ちても stuck が残る'
    sim.ctx.run = True
    a = sim.step(0.0, 1.0)
    return a == 'mppi', f'再スタート直後に脱出へ入った ({a!r})'


def _wrong(sim, secs, clearance=0.1, v=0.4, cmd=0.4):
    sim.ctx.route = types.SimpleNamespace(valid=True, blocked=True, clearance_m=clearance)
    out = []
    for _ in range(int(secs / DT)):
        sim.ctx.route_time = Clock.t + DT
        out.append(sim.step(v, cmd))
    return out


def t_wrong_way_turnaround():
    """逆向き (route の wrong_way) が 0.7 s 続いたら切り返しに入り、完了まで保持する。"""
    sim = Sim()
    run_up(sim)
    out = _wrong(sim, 0.6)
    if 'turnaround' in out:
        return False, '0.7 s より前に切り返しに入った'
    out = _wrong(sim, 0.3)
    if out[-1] != 'turnaround':
        return False, f'逆向きが続いても切り返しに入らない ({out[-1]!r})'
    # 切り返し中は前後進をくり返す (前 0.35 / 後 -0.35)。スタック判定に取られない
    for k in range(int(5.0 / DT)):
        v = 0.35 if (k // 20) % 2 == 0 else -0.35
        sim.ctx.route_time = Clock.t + DT
        a = sim.step(v, v)
        if a != 'turnaround':
            return False, f'切り返しの途中で外れた ({a!r}, stuck={sim.ctx.stuck_reason!r})'
    sim.ctx.route = types.SimpleNamespace(valid=True, blocked=False, clearance_m=0.1)
    sim.ctx.turnaround_done = True
    sim.step(0.2, 0.2)
    a = sim.step(1.0, 1.0)
    return a == 'mppi', f'完了後に通常走行へ戻らない ({a!r})'


def t_wrong_way_needs_pose():
    """ルートから離れている (自己位置が怪しい) ときは、逆向きでも切り返さない。"""
    sim = Sim()
    run_up(sim)
    out = _wrong(sim, 2.0, clearance=1.0)
    return 'turnaround' not in out, f'ルートから 1 m 離れているのに切り返した'


def main():
    results = [
        scenario('衝突 (IMU) で入った脱出を最後まで続ける', t_collision_runs_to_end),
        scenario('no_wheel_motion で入った脱出を最後まで続ける', t_no_wheel_motion_runs_to_end),
        scenario('deadlock で入った脱出を最後まで続ける', t_deadlock_runs_to_end),
        scenario('脱出完了 → 通常走行・衝突 cooldown', t_back_to_drive_after_done),
        scenario('脱出コントローラが無応答でも一定時間で抜ける', t_latch_has_limit),
        scenario('脱出中の停止で stuck を解く', t_stop_releases),
        scenario('逆向きが続いたら切り返し、完了まで保持する', t_wrong_way_turnaround),
        scenario('自己位置が怪しいときは切り返さない', t_wrong_way_needs_pose),
    ]
    passed = sum(results)
    print(f'\n=== {passed}/{len(results)} 件成功 ===')
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
