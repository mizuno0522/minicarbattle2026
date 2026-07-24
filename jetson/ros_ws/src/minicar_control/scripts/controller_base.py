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

import rclpy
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

        self.create_subscription(String, '/active_controller',
                                 self._cb_active, 10)
        self._pub_cmd = self.create_publisher(DriveCommand, '/drive_cmd', 10)

        self.create_timer(1.0 / rate_hz, self._tick)

    # -----------------------------------------------------------------
    def _cb_active(self, msg: String):
        active = self.always_active or (msg.data == self.controller_name)
        if active != self.active:
            self.active = active
            if active:
                self.get_logger().info(f"{self.controller_name}: ACTIVE")
                self.on_activate()
            else:
                self.get_logger().info(f"{self.controller_name}: inactive")
                self.on_deactivate()

    def _tick(self):
        if not self.active:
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
