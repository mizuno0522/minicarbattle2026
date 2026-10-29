#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
コントローラ共通基底クラス。

BehaviorTree が /active_controller に自分の名前を publish している間だけ
指令を出す。これにより「どのコントローラが車を動かしているか」が
常に 1 つに定まり、優先度の競合で挙動が読めなくなる事態を防ぐ。

cmd_arbiter 側の優先度は、BT を経由しない安全系の割り込み
(ウォッチドッグ等) のために残してある。
"""

import math

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from std_msgs.msg import String

from minicar_msgs.msg import DriveCommand


# 優先度 (大きいほど優先)
PRIORITY_TELEOP = 200      # 手動操作は常に最優先
PRIORITY_RECOVERY = 120    # スタック脱出
PRIORITY_PARKING = 90
PRIORITY_OVERTAKE = 70     # 他車回避・追い越し (決勝の3台同時走行)
PRIORITY_WALL_FOLLOW = 60
PRIORITY_LANE_FOLLOW = 50
PRIORITY_IDLE = 10


class ControllerBase(Node):

    def __init__(self, node_name, controller_name, priority, rate_hz=30.0):
        super().__init__(node_name)

        self.controller_name = controller_name
        self.priority = priority

        self.declare_parameter('always_active', False)
        self.always_active = bool(self.get_parameter('always_active').value)

        self.active = self.always_active
        self._was_active = False
        # 選ばれている間だけ購読する入力 (create_input)。✎ 2026-09-28: 使われていない制御器も
        # センサを 20〜50 Hz で購読し続けていて、rclpy は受け取るたびの手間が大きいので、1 台あたり
        # 約 60% の CPU を何もせずに使っていた。選ばれたら購読を始め、required_inputs がそろうか
        # activate_wait_s が過ぎるまでブレーキで待ってから on_activate を呼ぶ
        self.declare_parameter('activate_wait_s', 0.3)
        self._activate_wait = float(self.get_parameter('activate_wait_s').value)
        self.required_inputs = set()
        self._inputs = []                  # (msg_type, topic, callback, qos)
        self._input_subs = []
        self._got = set()
        self._pending_activate = False
        self._t_activate = 0.0

        self.create_subscription(String, '/active_controller',
                                 self._cb_active, 10)
        self._pub_cmd = self.create_publisher(DriveCommand, '/drive_cmd', 10)

        # 使われていない間はタイマーを止める (✎ 2026-09-28)。rclpy は起こされるたびに購読・タイマーを全部
        # 並べ直すので、何もしない 30 Hz のタイマーでも 1 ノードあたり数 % の CPU を使っていた (7 つの制御器で
        # ほぼ 1 コアの一部)。選ばれた瞬間 (_cb_active) に再開する
        self._timer = self.create_timer(1.0 / rate_hz, self._tick)
        if not self.active:
            self._timer.cancel()

    # -----------------------------------------------------------------
    def create_input(self, msg_type, topic, callback, qos):
        """選ばれている間だけ購読する入力を登録する (create_subscription の代わり)。"""
        self._inputs.append((msg_type, topic, callback, qos))
        if self.active:
            self._subscribe_one(msg_type, topic, callback, qos)

    def _subscribe_one(self, msg_type, topic, callback, qos):
        def cb(m, _t=topic, _cb=callback):
            self._got.add(_t)
            _cb(m)
        self._input_subs.append(self.create_subscription(msg_type, topic, cb, qos))

    def _open_inputs(self):
        self._got.clear()
        for spec in self._inputs:
            self._subscribe_one(*spec)

    def _close_inputs(self):
        for s in self._input_subs:
            self.destroy_subscription(s)
        self._input_subs = []

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb_active(self, msg: String):
        active = self.always_active or (msg.data == self.controller_name)
        if active != self.active:
            self.active = active
            if active:
                self.get_logger().info(f"{self.controller_name}: ACTIVE")
                if self._inputs and not self._input_subs:
                    self._open_inputs()
                    self._pending_activate = True
                    self._t_activate = self._now_s()
                else:
                    self.on_activate()
                self._timer.reset()
            else:
                self.get_logger().info(f"{self.controller_name}: inactive")
                self._timer.cancel()
                if not self.always_active:
                    self._close_inputs()
                if self._pending_activate:
                    self._pending_activate = False     # on_activate 前に外れた
                else:
                    self.on_deactivate()

    def _tick(self):
        if not self.active:
            return
        if self._pending_activate:
            if (self.required_inputs <= self._got
                    or self._now_s() - self._t_activate > self._activate_wait):
                missing = self.required_inputs - self._got
                if missing:
                    self.get_logger().warn(f"{self.controller_name}: 入力がそろわないまま開始 ({sorted(missing)})")
                self._pending_activate = False
                self.on_activate()
            else:
                cmd = make_cmd(speed_mps=0.0, brake=True)      # 入力がそろうまで止まって待つ
                cmd.header.stamp = self.get_clock().now().to_msg()
                cmd.source = self.controller_name
                cmd.priority = self.priority
                self._pub_cmd.publish(cmd)
                return
        cmd = self.compute()
        if cmd is None:
            return
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.source = self.controller_name
        cmd.priority = self.priority
        self._pub_cmd.publish(cmd)

    # -----------------------------------------------------------------
    # サブクラスが実装する
    # -----------------------------------------------------------------
    def compute(self) -> DriveCommand:
        """毎周期呼ばれる。None を返すと指令を出さない。"""
        raise NotImplementedError

    def on_activate(self):
        """アクティブになった瞬間に呼ばれる (内部状態のリセット等)。"""

    def on_deactivate(self):
        """非アクティブになった瞬間に呼ばれる。"""


def steer_map_from_params(cmd, kappa):
    """パラメータ steer_map_cmd / steer_map_kappa (舵の指令 ↔ 曲率 [1/m] の表) を (指令, 曲率) の組にする。
    3 点未満・長さ違い・曲率が単調増加でなければ None (比例の steer_scale を使う)。"""
    cmd = [float(c) for c in cmd]
    kappa = [float(k) for k in kappa]
    if len(cmd) < 3 or len(cmd) != len(kappa):
        return None
    if any(b <= a for a, b in zip(cmd, cmd[1:])) or any(b <= a for a, b in zip(kappa, kappa[1:])):
        return None
    return (cmd, kappa)


def steer_to_norm(steer_rad, steer_scale, steer_map, wheelbase_m):
    """舵角 [rad] → 舵の指令 (-1〜1)。表があれば曲率 tan(舵角)/L を表で指令に直し、無ければ steer_rad × steer_scale"""
    if steer_map is None:
        return max(-1.0, min(1.0, steer_rad * steer_scale))
    cmd, kappa = steer_map
    k = math.tan(steer_rad) / wheelbase_m
    if k <= kappa[0]:
        return max(-1.0, cmd[0])
    if k >= kappa[-1]:
        return min(1.0, cmd[-1])
    for i in range(1, len(kappa)):
        if k <= kappa[i]:
            u = (k - kappa[i - 1]) / (kappa[i] - kappa[i - 1])
            return max(-1.0, min(1.0, cmd[i - 1] + u * (cmd[i] - cmd[i - 1])))
    return min(1.0, cmd[-1])


def make_cmd(speed_mps=0.0, steer_norm=0.0, brake=False, disarm=False,
             throttle_norm=None, timeout_s=0.0):
    """DriveCommand の生成ヘルパ。"""
    c = DriveCommand()
    c.steer_norm = float(steer_norm)
    c.brake = bool(brake)
    c.disarm = bool(disarm)
    c.timeout_s = float(timeout_s)
    if throttle_norm is not None:
        c.use_raw_throttle = True
        c.throttle_norm = float(throttle_norm)
    else:
        c.use_raw_throttle = False
        c.speed_mps = float(speed_mps)
    return c


def spin_controller(cls):
    """main() の定型処理。"""
    def main(args=None):
        rclpy.init(args=args)
        node = cls()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
    return main
