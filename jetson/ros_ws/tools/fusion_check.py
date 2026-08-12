#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
走行中のフュージョン精度を真値と突き合わせる。

  /imu/yaw       … sim の真値ヨー (vehicle_sim が出す)
  /fusion/state  … フュージョンのヨー / バイアス推定 / 鮮度
比較のため、素のジャイロ積分 (バイアス補正なし) も自前で持つ。
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from minicar_msgs.msg import FusionState, PlanStatus


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class FusionCheck(Node):

    def __init__(self):
        super().__init__('fusion_check')
        self.truth = None
        self.raw_yaw = None
        self.last_t = None
        self.err = []
        self.raw_err = []
        self.bias = []
        self.health = []
        self.plan_valid = 0
        self.plan_total = 0
        self.plan_blocked = 0
        self.route_err = []
        self.route_wrong = 0
        self.route_n = 0
        self.mag_ok = 0
        self.mag_total = 0
        self.dropped = 0
        self.create_subscription(Float32, '/imu/yaw', self.cb_truth, 20)
        self.create_subscription(Float32, '/imu/yaw_rate', self.cb_rate, 20)
        self.create_subscription(FusionState, '/fusion/state', self.cb_fusion, 20)
        self.create_subscription(PlanStatus, '/plan/status', self.cb_plan, 20)
        self.create_subscription(PlanStatus, '/route/status', self.cb_route, 20)
        self.create_timer(10.0, self.report)
        self.get_logger().info('fusion_check up')

    def cb_truth(self, m):
        self.truth = float(m.data)
        if self.raw_yaw is None:
            self.raw_yaw = self.truth

    def cb_rate(self, m):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_t is not None and self.raw_yaw is not None:
            self.raw_yaw = wrap(self.raw_yaw + float(m.data) * (now - self.last_t))
        self.last_t = now

    def cb_fusion(self, m):
        if self.truth is None:
            return
        self.err.append(abs(wrap(m.yaw_rad - self.truth)))
        if self.raw_yaw is not None:
            self.raw_err.append(abs(wrap(self.raw_yaw - self.truth)))
        self.bias.append(m.gyro_bias_radps)
        self.health.append(m.data_health)
        self.mag_total += 1
        self.mag_ok += 1 if m.ok_mag else 0
        self.dropped = m.n_dropped

    def cb_route(self, m):
        """参照ライン (大域ルート) との横誤差。走行の正確さの指標。"""
        self.route_n += 1
        if m.valid:
            self.route_err.append(abs(m.lateral_offset_m))
        if m.blocked:
            self.route_wrong += 1

    def cb_plan(self, m):
        self.plan_total += 1
        self.plan_valid += 1 if m.valid else 0
        self.plan_blocked += 1 if m.blocked else 0

    def report(self):
        if not self.err:
            return
        e = np.array(self.err)
        r = np.array(self.raw_err) if self.raw_err else np.array([0.0])
        b = np.array(self.bias)
        h = np.array(self.health)
        self.get_logger().info(
            f'ヨー誤差 平均={math.degrees(e.mean()):.2f}deg 最大={math.degrees(e.max()):.2f}deg | '
            f'素の積分 平均={math.degrees(r.mean()):.2f}deg 最大={math.degrees(r.max()):.2f}deg | '
            f'バイアス推定={math.degrees(b[-1]):.2f}deg/s (真値0.70) | '
            f'地磁気採用率={100.0*self.mag_ok/max(1,self.mag_total):.0f}% | '
            f'鮮度={h.mean():.2f} 古くて破棄={self.dropped} | '
            f'経路 valid={100.0*self.plan_valid/max(1,self.plan_total):.0f}% '
            f'blocked={100.0*self.plan_blocked/max(1,self.plan_total):.0f}% | '
            f'参照ライン誤差 平均={np.mean(self.route_err) if self.route_err else 0:.3f}m '
            f'最大={np.max(self.route_err) if self.route_err else 0:.3f}m '
            f'逆走={100.0*self.route_wrong/max(1,self.route_n):.0f}%')


def main():
    rclpy.init()
    n = FusionCheck()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
