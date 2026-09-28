#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ジョイスティック手動操作。

┌──────────────────────────────────────────────────────────────┐
│ ★ レース本番では絶対に起動しないこと ★                        │
│                                                              │
│ レギュレーション:                                              │
│   ・「外部からの制御は不可」(車両規定)                          │
│   ・「遠隔操作した時(スタート以外で)」→ 失格                   │
│                                                              │
│ 本ノードは調整・試走・搬送時の動作確認専用。                     │
│ minicar_bringup の race.launch.py には含めていない。            │
└──────────────────────────────────────────────────────────────┘

デッドマンボタンを押している間だけ指令を出す。
離した瞬間に指令が止まり、アービタのタイムアウトで中立へ落ちる。
"""

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node

import pygame

from std_msgs.msg import Bool
from minicar_msgs.msg import DriveCommand


PRIORITY_TELEOP = 200


class JoystickTeleop(Node):

    def __init__(self):
        super().__init__('joystick_teleop')

        self.declare_parameter('rate_hz', 30.0)
        self.declare_parameter('axis_steer', 2)       # 右スティック X
        self.declare_parameter('axis_throttle', 1)    # 左スティック Y
        self.declare_parameter('button_deadman', 4)   # L1
        self.declare_parameter('button_boost', 5)     # R1
        self.declare_parameter('invert_steer', False)
        self.declare_parameter('deadzone', 0.12)
        self.declare_parameter('max_speed_mps', 1.2)
        self.declare_parameter('boost_speed_mps', 2.2)
        self.declare_parameter('publish_run', False)  # true なら /run も操作する

        p = self.get_parameter
        self.ax_steer = int(p('axis_steer').value)
        self.ax_thr = int(p('axis_throttle').value)
        self.btn_dead = int(p('button_deadman').value)
        self.btn_boost = int(p('button_boost').value)
        self.invert = bool(p('invert_steer').value)
        self.deadzone = float(p('deadzone').value)
        self.max_speed = float(p('max_speed_mps').value)
        self.boost_speed = float(p('boost_speed_mps').value)
        self.publish_run = bool(p('publish_run').value)

        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            self.get_logger().error("ジョイスティックが見つかりません")
            raise SystemExit(1)
        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()

        self.pub = self.create_publisher(DriveCommand, '/drive_cmd', 10)
        self.pub_run = self.create_publisher(Bool, '/run', 10)

        self._was_active = False
        self.create_timer(1.0 / float(p('rate_hz').value), self.update)

        self.get_logger().warn(
            f"手動操作モード: {self.joy.get_name()}\n"
            f"  ★本番走行では起動しないこと (遠隔操作は失格)★\n"
            f"  デッドマン: ボタン{self.btn_dead} を押している間だけ動きます"
        )

    def _dz(self, v):
        return 0.0 if abs(v) < self.deadzone else v

    def update(self):
        pygame.event.pump()

        active = bool(self.joy.get_button(self.btn_dead))
        if active != self._was_active:
            self.get_logger().info(f"デッドマン: {'ON' if active else 'OFF'}")
            self._was_active = active
            if self.publish_run:
                m = Bool()
                m.data = active
                self.pub_run.publish(m)

        if not active:
            # 指令を出さない。アービタがタイムアウトで中立へ落とす。
            return

        steer = self._dz(-self.joy.get_axis(self.ax_steer))
        if self.invert:
            steer = -steer
        thr = self._dz(-self.joy.get_axis(self.ax_thr))

        boost = bool(self.joy.get_button(self.btn_boost))
        vmax = self.boost_speed if boost else self.max_speed

        cmd = DriveCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.source = 'teleop'
        cmd.priority = PRIORITY_TELEOP
        cmd.speed_mps = float(thr * vmax)
        cmd.steer_norm = float(max(-1.0, min(1.0, steer)))
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = JoystickTeleop()
    except SystemExit:
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pygame.quit()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
