#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import pygame


class JoystickCmdVelNode(Node):
    def __init__(self):
        super().__init__('joystick_cmdvel_node')

        # /cmd_vel publisher
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # pygame 初期化
        pygame.init()
        pygame.joystick.init()

        try:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            self.get_logger().info(f"Connected to joystick: {self.joystick.get_name()}")
        except pygame.error:
            self.get_logger().error("Joystick not found")
            raise SystemExit

        # パラメータ（シミュレータ用のスケール）
        self.MAX_SPEED = 0.5    # [m/s]
        self.MAX_STEER = 1.0    # [rad] 約 28.6°
        self.DEADZONE = 0.1     # スティック無効範囲（割合）

        # 20Hz
        self.timer = self.create_timer(0.05, self.update)

    def apply_deadzone(self, val: float, dz: float) -> float:
        if abs(val) < dz:
            return 0.0
        return val

    def update(self):
        pygame.event.pump()

        msg = Twist()

        # 左スティック Y軸 → 前後速度（linear.x）
        y_axis = self.joystick.get_axis(1)      # 多くのコントローラで 1 が左Y
        speed = -y_axis * self.MAX_SPEED       # 前: +, 後: -

        speed = self.apply_deadzone(speed, self.DEADZONE * self.MAX_SPEED)
        msg.linear.x = float(speed)

        # 右スティック X軸 → 舵角（angular.z）
        x_axis = self.joystick.get_axis(2)      # 多くのコントローラで 2 が右X
        steering = x_axis * self.MAX_STEER     # 左: +, 右: -

        steering = self.apply_deadzone(steering, self.DEADZONE * self.MAX_STEER)
        msg.angular.z = float(steering)

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = JoystickCmdVelNode()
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
