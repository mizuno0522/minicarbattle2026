#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
駐車チャレンジ コントローラ (⑧ 決勝ラウンドのみ / ボーナス +2周)。

レギュレーション:
  - 3分経過後、1分以内にスタート位置と同じ番号の駐車枠へ入れる
  - 駐車モードへは自動で切り替わること
  - 駐車時、駆動モーターは自律停止していること (持ち上げ確認あり)
  - 枠へのアプローチでは逆走不可、バックのみ可
  - 枠内・線上は OK、枠外は NG、壁への接触は OK
  - 駐車チャレンジ中に他車と衝突した際は手動復帰可 (ペナルティなし)

寸法: 枠 幅50cm x 長さ124cm、車両 全長47cm x 全幅22cm 以内
      → 横の余裕は片側 14cm しかないので進入角度が重要。

状態遷移:
  SEARCH  枠が見つかるまで低速前進 (逆走は不可なのでコース順方向のまま)
  APPROACH 枠の手前の「進入点」へ向かう
  ALIGN   枠の軸に車体を合わせる。ずれが大きければ後退してやり直す
  ENTER   枠内へ前進
  SETTLE  停止して静定を待つ
  DONE    ESC をディスアーム (自律停止) して完了を通知
"""

import math

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Bool, String, UInt8
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range

from minicar_msgs.msg import ParkingTarget

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_PARKING)


ST_SEARCH = 0
ST_APPROACH = 1
ST_ALIGN = 2
ST_ENTER = 3
ST_SETTLE = 4
ST_DONE = 5

ST_NAMES = {ST_SEARCH: 'SEARCH', ST_APPROACH: 'APPROACH', ST_ALIGN: 'ALIGN',
            ST_ENTER: 'ENTER', ST_SETTLE: 'SETTLE', ST_DONE: 'DONE'}


class ParkingController(ControllerBase):

    def __init__(self):
        super().__init__('parking_controller', 'parking',
                         PRIORITY_PARKING, rate_hz=30.0)

        self.declare_parameter('search_speed_mps', 0.5)
        self.declare_parameter('approach_speed_mps', 0.45)
        self.declare_parameter('align_speed_mps', 0.30)
        self.declare_parameter('enter_speed_mps', 0.28)
        self.declare_parameter('reverse_speed_mps', -0.30)

        self.declare_parameter('approach_offset_m', 0.75)  # 枠中心から手前へ
        self.declare_parameter('entry_tolerance_m', 0.06)
        self.declare_parameter('yaw_tolerance_rad', 0.12)
        self.declare_parameter('enter_target_x_m', 0.05)   # 枠中心までの残距離

        self.declare_parameter('steer_gain', 2.0)
        self.declare_parameter('yaw_gain', 1.2)
        self.declare_parameter('max_steer_rad', 0.42)
        self.declare_parameter('steer_norm_per_rad', 2.38)

        self.declare_parameter('settle_time_s', 0.8)
        self.declare_parameter('detection_timeout_s', 0.6)
        self.declare_parameter('max_realign_attempts', 3)
        self.declare_parameter('realign_back_time_s', 0.9)
        # 制限時間 1 分。余裕を見て内部タイムアウトは短めに設定する。
        self.declare_parameter('total_timeout_s', 50.0)

        p = self.get_parameter
        self.v_search = float(p('search_speed_mps').value)
        self.v_approach = float(p('approach_speed_mps').value)
        self.v_align = float(p('align_speed_mps').value)
        self.v_enter = float(p('enter_speed_mps').value)
        self.v_reverse = float(p('reverse_speed_mps').value)
        self.approach_offset = float(p('approach_offset_m').value)
        self.tol_y = float(p('entry_tolerance_m').value)
        self.tol_yaw = float(p('yaw_tolerance_rad').value)
        self.enter_target_x = float(p('enter_target_x_m').value)
        self.k_steer = float(p('steer_gain').value)
        self.k_yaw = float(p('yaw_gain').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.steer_scale = float(p('steer_norm_per_rad').value)
        self.settle_time = float(p('settle_time_s').value)
        self.det_timeout = float(p('detection_timeout_s').value)
        self.max_realign = int(p('max_realign_attempts').value)
        self.realign_back = float(p('realign_back_time_s').value)
        self.total_timeout = float(p('total_timeout_s').value)

        # --- 入力 ---
        self.target = None
        self.target_time = None
        self.speed = 0.0
        self.front = float('inf')

        # --- 状態 ---
        self.state = ST_SEARCH
        self.state_start = None
        self.entry_time = None
        self.realign_count = 0
        self.completed = False

        self.create_subscription(ParkingTarget, '/parking_target',
                                 self.cb_target, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        # 超音波は実機ドライバに合わせ BEST_EFFORT で購読する
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Range, '/sensors/sonar_front', self.cb_front, sensor_qos)

        self.pub_done = self.create_publisher(Bool, '/behavior/parking_done', 10)
        self.pub_state = self.create_publisher(String, '/behavior/parking_state', 10)
        self.pub_slot = self.create_publisher(UInt8, '/parking/target_slot', 10)

    # -----------------------------------------------------------------
    def cb_target(self, msg: ParkingTarget):
        self.target = msg if msg.detected else None
        if msg.detected:
            self.target_time = self.get_clock().now()

    def cb_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x

    def cb_front(self, msg: Range):
        self.front = msg.range

    def on_activate(self):
        self.state = ST_SEARCH
        self.state_start = self.get_clock().now()
        self.entry_time = self.state_start
        self.realign_count = 0
        self.completed = False
        self._publish_done(False)
        self.get_logger().info("駐車チャレンジ開始")

    # -----------------------------------------------------------------
    def _elapsed(self):
        if self.state_start is None:
            return 0.0
        return (self.get_clock().now() - self.state_start).nanoseconds * 1e-9

    def _goto(self, state):
        if state != self.state:
            self.get_logger().info(
                f"駐車: {ST_NAMES[self.state]} → {ST_NAMES[state]}")
        self.state = state
        self.state_start = self.get_clock().now()
        s = String()
        s.data = ST_NAMES[state]
        self.pub_state.publish(s)

    def _publish_done(self, value):
        m = Bool()
        m.data = bool(value)
        self.pub_done.publish(m)

    def _target_fresh(self):
        if self.target is None or self.target_time is None:
            return False
        age = (self.get_clock().now() - self.target_time).nanoseconds * 1e-9
        return age < self.det_timeout

    def _to_norm(self, steer_rad):
        steer_rad = max(-self.max_steer, min(self.max_steer, steer_rad))
        return max(-1.0, min(1.0, steer_rad * self.steer_scale))

    # =================================================================
    def compute(self):
        # 完了後は必ずディスアームを出し続ける。
        # 「駐車時、駆動モーターは自律停止していること (持ち上げ確認実施)」
        if self.state == ST_DONE:
            return make_cmd(throttle_norm=0.0, steer_norm=0.0, disarm=True)

        # 制限時間切れ: 停止して現在位置で確定させる (枠外でも動き続けるよりまし)
        if self.entry_time is not None:
            total = (self.get_clock().now() - self.entry_time).nanoseconds * 1e-9
            if total > self.total_timeout:
                self.get_logger().warn("駐車タイムアウト。その場で停止します。")
                self._goto(ST_DONE)
                self._publish_done(True)
                return make_cmd(throttle_norm=0.0, disarm=True)

        # --- SEARCH: 枠が見えるまで低速前進 (逆走不可なので順方向のまま) ---
        if self.state == ST_SEARCH:
            if self._target_fresh():
                self._goto(ST_APPROACH)
            return make_cmd(speed_mps=self.v_search, steer_norm=0.0)

        if not self._target_fresh():
            # 見失った: 直前の状態を保ったまま低速で前進し、再検出を待つ
            if self._elapsed() > 2.0:
                self._goto(ST_SEARCH)
            return make_cmd(speed_mps=self.v_align * 0.7, steer_norm=0.0)

        t = self.target
        # 枠の進入点 = 枠中心から枠軸に沿って手前側へ approach_offset
        entry_x = t.x_m - self.approach_offset * math.cos(t.yaw_rad)
        entry_y = t.y_m - self.approach_offset * math.sin(t.yaw_rad)

        # --- APPROACH: 進入点へ向かう ---
        if self.state == ST_APPROACH:
            if entry_x < 0.12:
                self._goto(ST_ALIGN)
            heading = math.atan2(entry_y, max(0.15, entry_x))
            return make_cmd(speed_mps=self.v_approach,
                            steer_norm=self._to_norm(self.k_steer * heading))

        # --- ALIGN: 枠の軸に車体を合わせる ---
        if self.state == ST_ALIGN:
            lateral_ok = abs(t.y_m) < self.tol_y
            yaw_ok = abs(t.yaw_rad) < self.tol_yaw

            if lateral_ok and yaw_ok:
                self._goto(ST_ENTER)
                return make_cmd(speed_mps=self.v_enter, steer_norm=0.0)

            # ずれが大きい場合は一度下がってやり直す。
            # 前進しながらの微修正だけでは 14cm の余裕に収まらないことがある。
            if (abs(t.y_m) > self.tol_y * 3.0 or abs(t.yaw_rad) > self.tol_yaw * 3.0):
                if self.realign_count < self.max_realign:
                    self.realign_count += 1
                    self.get_logger().info(
                        f"位置ずれ大 (y={t.y_m:.3f} yaw={t.yaw_rad:.3f})。"
                        f"後退してやり直します {self.realign_count}/{self.max_realign}")
                    self._goto(ST_APPROACH)
                    # バックは許可されている
                    return make_cmd(speed_mps=self.v_reverse,
                                    steer_norm=self._to_norm(
                                        -self.k_steer * t.y_m))

            # 横偏差と方位偏差を同時に詰める
            steer = self.k_steer * t.y_m + self.k_yaw * t.yaw_rad
            return make_cmd(speed_mps=self.v_align,
                            steer_norm=self._to_norm(steer))

        # --- ENTER: 枠内へ前進 ---
        if self.state == ST_ENTER:
            if t.inside_slot and t.x_m < self.enter_target_x:
                self._goto(ST_SETTLE)
                return make_cmd(speed_mps=0.0, brake=True)

            # 壁に当たっても接触は OK だが、押し続けると motor が唸るので止める
            if math.isfinite(self.front) and self.front < 0.10:
                self._goto(ST_SETTLE)
                return make_cmd(speed_mps=0.0, brake=True)

            if self._elapsed() > 4.0:
                self._goto(ST_SETTLE)
                return make_cmd(speed_mps=0.0, brake=True)

            steer = self.k_steer * t.y_m + self.k_yaw * t.yaw_rad
            return make_cmd(speed_mps=self.v_enter,
                            steer_norm=self._to_norm(steer))

        # --- SETTLE: 停止を確認してからディスアーム ---
        if self.state == ST_SETTLE:
            if self._elapsed() > self.settle_time and abs(self.speed) < 0.05:
                self.get_logger().info(
                    f"駐車完了 (枠内={t.inside_slot} "
                    f"横ずれ={t.alignment_error_m:.3f}m)")
                self.completed = True
                self._publish_done(True)
                self._goto(ST_DONE)
                return make_cmd(throttle_norm=0.0, disarm=True)
            return make_cmd(speed_mps=0.0, brake=True)

        return make_cmd(speed_mps=0.0, brake=True)


main = spin_controller(ParkingController)

if __name__ == '__main__':
    main()
