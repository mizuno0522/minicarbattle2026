#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
スタック自動脱出コントローラ。

レギュレーション上、手動復帰は
  予選 +5s/回、決勝 △0.5周/回
のペナルティになり、「自動復帰できるマシンを優遇」と明記されている。
また「3秒以上のスタック / 走行不能」は救済(=審判が回収)の対象なので、
3 秒に達する前に自力で抜けきる必要がある。

脱出シーケンス:
  BACK  : 逆ハンドルを当てながら後退し、引っかかりを外す
  TURN  : 空いている側へ舵を切って前進
  VERIFY: 前方が開けていて実際に進んでいるか確認
  失敗したら BACK へ戻り、逆方向で再試行する (最大 max_attempts 回)

逆走に注意する:
  「マシンが逆走した時」も救済対象なので、脱出中に 180 度回ってしまうと
  意味がない。スタック検出時のヨー角を基準に、復帰後の向きが基準から
  ±max_heading_deviation 以内に収まる回頭方向を優先して選ぶ。
"""

import math

from std_msgs.msg import Bool, String
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry

from minicar_msgs.msg import LaneInfo

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_RECOVERY)


ST_BACK = 0
ST_TURN = 1
ST_VERIFY = 2
ST_DONE = 3

ST_NAMES = {ST_BACK: 'BACK', ST_TURN: 'TURN', ST_VERIFY: 'VERIFY', ST_DONE: 'DONE'}


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RecoveryController(ControllerBase):

    def __init__(self):
        super().__init__('recovery_controller', 'recovery',
                         PRIORITY_RECOVERY, rate_hz=30.0)

        self.declare_parameter('back_time_s', 0.55)
        self.declare_parameter('turn_time_s', 0.70)
        self.declare_parameter('verify_time_s', 0.40)
        self.declare_parameter('back_speed_mps', -0.45)
        self.declare_parameter('turn_speed_mps', 0.55)
        self.declare_parameter('steer_amplitude', 0.85)
        self.declare_parameter('max_attempts', 4)
        self.declare_parameter('clear_distance_m', 0.45)
        self.declare_parameter('progress_speed_mps', 0.15)
        self.declare_parameter('max_heading_deviation_rad', 1.4)   # 約80度
        self.declare_parameter('total_timeout_s', 6.0)

        p = self.get_parameter
        self.back_time = float(p('back_time_s').value)
        self.turn_time = float(p('turn_time_s').value)
        self.verify_time = float(p('verify_time_s').value)
        self.back_speed = float(p('back_speed_mps').value)
        self.turn_speed = float(p('turn_speed_mps').value)
        self.steer_amp = float(p('steer_amplitude').value)
        self.max_attempts = int(p('max_attempts').value)
        self.clear_dist = float(p('clear_distance_m').value)
        self.progress_speed = float(p('progress_speed_mps').value)
        self.max_dev = float(p('max_heading_deviation_rad').value)
        self.total_timeout = float(p('total_timeout_s').value)

        # --- 入力 ---
        self.front = float('inf')
        self.tof_l = float('inf')
        self.tof_r = float('inf')
        self.speed = 0.0
        self.yaw = 0.0
        self.lane = None

        # --- 状態 ---
        self.state = ST_BACK
        self.state_start = None
        self.attempt = 0
        self.escape_dir = 1        # +1: 左へ回頭 / -1: 右へ回頭
        self.entry_yaw = 0.0
        self.entry_time = None

        self.create_subscription(Range, '/sensors/sonar_front', self.cb_front, 10)
        self.create_subscription(Range, '/sensors/tof_left', self.cb_left, 10)
        self.create_subscription(Range, '/sensors/tof_right', self.cb_right, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)

        self.pub_done = self.create_publisher(Bool, '/behavior/recovery_done', 10)
        self.pub_state = self.create_publisher(String, '/behavior/recovery_state', 10)

    # -----------------------------------------------------------------
    def cb_front(self, msg: Range):
        self.front = msg.range

    def cb_left(self, msg: Range):
        self.tof_l = msg.range

    def cb_right(self, msg: Range):
        self.tof_r = msg.range

    def cb_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def cb_lane(self, msg: LaneInfo):
        self.lane = msg

    # -----------------------------------------------------------------
    def on_activate(self):
        self.state = ST_BACK
        self.state_start = self.get_clock().now()
        self.entry_time = self.state_start
        self.entry_yaw = self.yaw
        self.attempt = 0
        self.escape_dir = self._choose_direction()
        self._publish_done(False)
        self.get_logger().warn(
            f"スタック脱出開始 (逃げる方向={'左' if self.escape_dir > 0 else '右'})"
        )

    def on_deactivate(self):
        self._publish_done(False)

    # -----------------------------------------------------------------
    def _choose_direction(self):
        """
        空いている側を優先しつつ、脱出後の向きが元の進行方向から
        大きく外れない側を選ぶ (逆走による救済を避けるため)。
        """
        left = self.tof_l if math.isfinite(self.tof_l) else 2.0
        right = self.tof_r if math.isfinite(self.tof_r) else 2.0

        # コリドー情報があればそちらを優先 (壁の向こう側は見えていない)
        if self.lane is not None and self.lane.valid:
            left = max(left, self.lane.left_margin_m)
            right = max(right, self.lane.right_margin_m)

        base = 1 if left > right else -1

        # 既に元の向きから外れているなら、戻す側へ回頭する
        dev = wrap_pi(self.yaw - self.entry_yaw)
        if abs(dev) > self.max_dev:
            return -1 if dev > 0 else 1
        return base

    def _elapsed(self):
        if self.state_start is None:
            return 0.0
        return (self.get_clock().now() - self.state_start).nanoseconds * 1e-9

    def _goto(self, state):
        self.state = state
        self.state_start = self.get_clock().now()
        s = String()
        s.data = ST_NAMES[state]
        self.pub_state.publish(s)

    def _publish_done(self, value):
        m = Bool()
        m.data = bool(value)
        self.pub_done.publish(m)

    # =================================================================
    def compute(self):
        t = self._elapsed()

        # 全体タイムアウト: これ以上続けても抜けられないので通常走行へ戻す
        if self.entry_time is not None:
            total = (self.get_clock().now() - self.entry_time).nanoseconds * 1e-9
            if total > self.total_timeout:
                self.get_logger().error(
                    "脱出タイムアウト。通常走行に戻して復帰を試みます。")
                self._publish_done(True)
                return make_cmd(speed_mps=self.progress_speed, steer_norm=0.0)

        # --- BACK: 逆ハンを当てながら後退 ---
        if self.state == ST_BACK:
            if t > self.back_time:
                self._goto(ST_TURN)
            # 後退時は舵を逃げたい方向と逆に切ると、前進時に狙いの向きになる
            return make_cmd(speed_mps=self.back_speed,
                            steer_norm=-self.escape_dir * self.steer_amp)

        # --- TURN: 空いている側へ前進 ---
        if self.state == ST_TURN:
            if t > self.turn_time:
                self._goto(ST_VERIFY)
            return make_cmd(speed_mps=self.turn_speed,
                            steer_norm=self.escape_dir * self.steer_amp)

        # --- VERIFY: 実際に進めているか確認 ---
        if self.state == ST_VERIFY:
            front_clear = (not math.isfinite(self.front)
                           or self.front > self.clear_dist)
            moving = self.speed > self.progress_speed
            lane_ok = self.lane is not None and self.lane.valid

            if t > self.verify_time:
                if front_clear and moving and lane_ok:
                    self.get_logger().info("脱出成功")
                    self._goto(ST_DONE)
                    self._publish_done(True)
                else:
                    self.attempt += 1
                    if self.attempt >= self.max_attempts:
                        self.get_logger().error(
                            f"脱出失敗 ({self.attempt}回)。"
                            f"通常走行へ戻します。")
                        self._publish_done(True)
                        self._goto(ST_DONE)
                    else:
                        # 逆方向で再試行
                        self.escape_dir *= -1
                        self.get_logger().warn(
                            f"脱出リトライ {self.attempt}/{self.max_attempts} "
                            f"(方向={'左' if self.escape_dir > 0 else '右'})")
                        self._goto(ST_BACK)

            return make_cmd(speed_mps=self.progress_speed,
                            steer_norm=self.escape_dir * 0.2)

        # --- DONE ---
        return make_cmd(speed_mps=self.progress_speed, steer_norm=0.0)


main = spin_controller(RecoveryController)

if __name__ == '__main__':
    main()
