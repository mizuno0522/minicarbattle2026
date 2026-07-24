#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Int32
from wall_state.msg import WallFollowMode


class PathNode(Node):

    STATE_IDLE = 0
    STATE_RUNNING = 1
    STATE_STOPPED = 2
    STATE_BACK = 3
    STATE_AVOID = 4

    def __init__(self):
        super().__init__('path_node')

        # パラメータ
        self.declare_parameter('v_nominal', 0.3)
        self.declare_parameter('v_slow', 0.2)
        self.declare_parameter('stop_dist', 0.25)
        self.declare_parameter('slow_dist', 0.50)
        self.declare_parameter('back_time', 0.4)
        self.declare_parameter('avoid_time', 0.4)
        self.declare_parameter('avoid_turn_speed', 0.8)

        self.v_nominal = self.get_parameter('v_nominal').value
        self.v_slow = self.get_parameter('v_slow').value
        self.stop_dist = self.get_parameter('stop_dist').value
        self.slow_dist = self.get_parameter('slow_dist').value
        self.back_time = self.get_parameter('back_time').value
        self.avoid_time = self.get_parameter('avoid_time').value
        self.avoid_turn_speed = self.get_parameter('avoid_turn_speed').value

        # 状態
        self.state = self.STATE_IDLE
        self.state_start_time = self.get_clock().now()

        # /run フラグ
        self.start_flag = False

        # センサ値
        self.front_dist = float('inf')
        self.front_left = float('inf')
        self.front_right = float('inf')

        # 回避方向
        self.avoid_dir = +1

        # Subscriber
        self.create_subscription(Range, '/sonar/front_center', self.front_cb, 10)
        self.create_subscription(Range, '/sonar/front_left', self.front_left_cb, 10)
        self.create_subscription(Range, '/sonar/front_right', self.front_right_cb, 10)
        self.create_subscription(Bool, '/run', self.run_cb, 10)

        # Publisher
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.pub_mode = self.create_publisher(WallFollowMode, '/wall_follow_mode', 10)
        self.pub_path_state = self.create_publisher(Int32, '/path_state', 10)

        # 初期出力
        cmd = Twist()
        self.pub_cmd.publish(cmd)

        mode = WallFollowMode()
        mode.mode = WallFollowMode.LEFT
        self.pub_mode.publish(mode)

        # Timer
        self.timer = self.create_timer(0.05, self.update)

        self.get_logger().info("PathNode with /run + avoidance + /path_state started.")

    # =========================================================
    # Callbacks
    # =========================================================
    def front_cb(self, msg):
        self.front_dist = msg.range

    def front_left_cb(self, msg):
        self.front_left = msg.range

    def front_right_cb(self, msg):
        self.front_right = msg.range

    def run_cb(self, msg):
        if msg.data:
            self.start_flag = True
            self.change_state(self.STATE_RUNNING)
            self.get_logger().info("/run=True → RUNNING")
        else:
            self.start_flag = False
            self.change_state(self.STATE_IDLE)
            self.get_logger().info("/run=False → IDLE")

    # =========================================================
    # State change helper
    # =========================================================
    def change_state(self, new_state):
        if self.state != new_state:

            # ★ 改善案②：STOPPED に入る瞬間に avoid_dir を決める
            if new_state == self.STATE_STOPPED:
                if self.front_left < self.front_right:
                    self.avoid_dir = -1  # 左が近い → 右へ避ける
                elif self.front_right < self.front_left:
                    self.avoid_dir = +1  # 右が近い → 左へ避ける
                else:
                    self.avoid_dir = +1

                self.get_logger().info(
                    f"STATE → {new_state} (avoid_dir={self.avoid_dir})"
                )
            else:
                self.get_logger().info(f"STATE → {new_state}")

            self.state = new_state
            self.state_start_time = self.get_clock().now()
            self.publish_path_state()

    def publish_path_state(self):
        msg = Int32()
        if self.state == self.STATE_IDLE:
            msg.data = 0
        elif self.state == self.STATE_RUNNING:
            msg.data = 1
        else:
            msg.data = 2
        self.pub_path_state.publish(msg)

    # =========================================================
    # Main update
    # =========================================================
    def update(self):

        if not self.start_flag:
            self.change_state(self.STATE_IDLE)
            self.publish_path_state()
            self.pub_cmd.publish(Twist())
            return

        now = self.get_clock().now()
        dt = (now - self.state_start_time).nanoseconds * 1e-9

        # -------------------------
        # 状態遷移
        # -------------------------
        if self.state == self.STATE_RUNNING:

            # ★ 改善案①：STOP 判定を 3 つの前方センサーで行う
            if min(self.front_dist, self.front_left, self.front_right) < self.stop_dist:
                self.change_state(self.STATE_STOPPED)

        elif self.state == self.STATE_STOPPED:
            if dt > 0.5:
                self.change_state(self.STATE_BACK)

        elif self.state == self.STATE_BACK:
            if dt > self.back_time:
                self.change_state(self.STATE_AVOID)

        elif self.state == self.STATE_AVOID:

            # ★ 改善案④：RUNNING 復帰条件を 3 つの前方センサーで判定
            if dt > self.avoid_time:
                if (
                    self.front_dist > self.slow_dist and
                    self.front_left > self.slow_dist and
                    self.front_right > self.slow_dist
                ):
                    self.change_state(self.STATE_RUNNING)
                else:
                    self.change_state(self.STATE_STOPPED)

        # -------------------------
        # Speed command
        # -------------------------
        cmd = Twist()

        if self.state == self.STATE_IDLE:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        elif self.state == self.STATE_RUNNING:
            cmd.linear.x = self.compute_speed()
            cmd.angular.z = 0.0

        elif self.state == self.STATE_STOPPED:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        elif self.state == self.STATE_BACK:
            cmd.linear.x = -self.v_nominal
            cmd.angular.z = 0.3 * self.avoid_dir

        elif self.state == self.STATE_AVOID:
            cmd.linear.x = self.v_nominal
            cmd.angular.z = self.avoid_dir * self.avoid_turn_speed

        self.pub_cmd.publish(cmd)
        self.publish_path_state()

    # =========================================================
    # Speed logic
    # =========================================================
    def compute_speed(self):
        d = self.front_dist

        if d < self.stop_dist:
            return 0.0
        elif d < self.slow_dist:
            return self.v_slow
        else:
            return self.v_nominal


def main(args=None):
    rclpy.init(args=args)
    node = PathNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
