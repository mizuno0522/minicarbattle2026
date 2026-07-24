#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
壁沿い走行コントローラ。カメラが使えない場面の代替。

主な用途:
  ① トンネル (漆黒シートで色情報が完全に消える)
  ③ ライトかく乱ゾーンで色検出が破綻したとき
  ⑤ 狭い道での中心維持 (左右 ToF は近距離で高精度)

左右 VL53L1X の差分で中心を維持する。
片側しか見えない場合は、その壁から一定距離を保つ片側追従に切り替える。
前方 HC-SR04 は速度制限にのみ使う (障害物で止まると救済扱いになるため)。
"""

import math

from std_msgs.msg import Float32
from sensor_msgs.msg import Range

from minicar_msgs.msg import ZoneState

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_WALL_FOLLOW)


class WallFollowController(ControllerBase):

    def __init__(self):
        super().__init__('wall_follow_controller', 'wall_follow',
                         PRIORITY_WALL_FOLLOW, rate_hz=30.0)

        self.declare_parameter('center_kp', 2.2)      # 左右差 → 舵角
        self.declare_parameter('center_kd', 0.35)
        self.declare_parameter('single_side_target_m', 0.22)
        self.declare_parameter('single_side_kp', 2.6)
        self.declare_parameter('max_steer_rad', 0.42)
        self.declare_parameter('steer_norm_per_rad', 2.38)

        self.declare_parameter('v_nominal', 0.9)
        self.declare_parameter('v_narrow', 0.6)
        self.declare_parameter('v_min', 0.35)
        self.declare_parameter('front_slow_distance_m', 0.7)
        self.declare_parameter('front_stop_distance_m', 0.2)

        self.declare_parameter('sensor_timeout_s', 0.4)
        self.declare_parameter('max_valid_range_m', 1.2)

        p = self.get_parameter
        self.kp = float(p('center_kp').value)
        self.kd = float(p('center_kd').value)
        self.single_target = float(p('single_side_target_m').value)
        self.single_kp = float(p('single_side_kp').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.steer_scale = float(p('steer_norm_per_rad').value)
        self.v_nominal = float(p('v_nominal').value)
        self.v_narrow = float(p('v_narrow').value)
        self.v_min = float(p('v_min').value)
        self.front_slow = float(p('front_slow_distance_m').value)
        self.front_stop = float(p('front_stop_distance_m').value)
        self.timeout = float(p('sensor_timeout_s').value)
        self.max_range = float(p('max_valid_range_m').value)

        self.left = None
        self.right = None
        self.left_time = None
        self.right_time = None
        self.front = float('inf')
        self.zone = None

        self.prev_error = 0.0
        self.prev_time = None

        self.create_subscription(Range, '/sensors/tof_left', self.cb_left, 10)
        self.create_subscription(Range, '/sensors/tof_right', self.cb_right, 10)
        self.create_subscription(Range, '/sensors/sonar_front', self.cb_front, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)

        self.pub_dbg = self.create_publisher(Float32, '/control/wall_error', 10)

    # -----------------------------------------------------------------
    def cb_left(self, msg: Range):
        self.left = msg.range if math.isfinite(msg.range) else None
        self.left_time = self.get_clock().now()

    def cb_right(self, msg: Range):
        self.right = msg.range if math.isfinite(msg.range) else None
        self.right_time = self.get_clock().now()

    def cb_front(self, msg: Range):
        self.front = msg.range

    def cb_zone(self, msg: ZoneState):
        self.zone = msg

    def on_activate(self):
        self.prev_error = 0.0
        self.prev_time = None

    # -----------------------------------------------------------------
    def _valid(self, value, stamp):
        if value is None or stamp is None:
            return None
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if age > self.timeout:
            return None
        if value > self.max_range:
            return None
        return value

    # =================================================================
    def compute(self):
        left = self._valid(self.left, self.left_time)
        right = self._valid(self.right, self.right_time)

        now = self.get_clock().now()
        dt = 0.033
        if self.prev_time is not None:
            dt = max(1e-3, (now - self.prev_time).nanoseconds * 1e-9)
        self.prev_time = now

        if left is not None and right is not None:
            # 両側が見える: 中心維持。誤差 +なら左が広い → 左へ寄せる
            error = left - right
            derivative = (error - self.prev_error) / dt
            steer = self.kp * error * 0.5 + self.kd * derivative
        elif left is not None:
            # 左壁のみ: 一定距離を保つ
            error = self.single_target - left
            derivative = (error - self.prev_error) / dt
            steer = -(self.single_kp * error + self.kd * derivative)
        elif right is not None:
            error = self.single_target - right
            derivative = (error - self.prev_error) / dt
            steer = self.single_kp * error + self.kd * derivative
        else:
            # 両側とも見えない: 直進で低速前進し、壁を探す。
            # 停止すると 3 秒で救済扱いになるので止めない。
            self.prev_error = 0.0
            return make_cmd(speed_mps=self.v_min, steer_norm=0.0)

        self.prev_error = error
        steer = max(-self.max_steer, min(self.max_steer, steer))

        speed = self.v_nominal
        if self.zone is not None and self.zone.zone == ZoneState.ZONE_NARROW:
            speed = self.v_narrow

        # 前方距離による減速
        if math.isfinite(self.front):
            if self.front < self.front_stop:
                speed = self.v_min
            elif self.front < self.front_slow:
                ratio = ((self.front - self.front_stop)
                         / (self.front_slow - self.front_stop))
                speed = self.v_min + ratio * (speed - self.v_min)

        m = Float32()
        m.data = float(error)
        self.pub_dbg.publish(m)

        return make_cmd(speed_mps=speed,
                        steer_norm=max(-1.0, min(1.0, steer * self.steer_scale)))


main = spin_controller(WallFollowController)

if __name__ == '__main__':
    main()
