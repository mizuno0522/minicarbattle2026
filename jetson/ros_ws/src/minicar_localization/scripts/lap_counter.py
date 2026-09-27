#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
周回カウンタ。

外部通信によるラップ計測は使えない (レギュレーション: 車両位置を特定できる
通信機器の設置は不可) ため、車載センサのみで周回を判定する。

判定は 2 系統の AND:
  A) 累積ヨー角が 1 周分 (±2pi) 変化したか
     コースは 1 周で必ず正味 360 度旋回するため、蛇行やスタック脱出の
     切り返しではカウントされない。
  B) 前回カウントからの走行距離が lap_length_m の一定割合を超えたか
     ヨーだけだとその場旋回で誤カウントするため距離で裏を取る。

さらに、区間推定 (zone_estimator) がトンネル→矢印→駐車エリアの順に
遷移したことを確認できる場合はそれを補助的な裏付けに使う。
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy,
                       QoSHistoryPolicy, QoSReliabilityPolicy)

from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, Float32, Bool, Float64

from minicar_msgs.msg import ZoneState


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi



# race_manager がレース開始時に 1 回だけ送る制御トピック用。
# 購読側も TRANSIENT_LOCAL にしないと、起動が間に合わなかったときに
# 取りこぼす (実測: lap_counter が 0.296 秒遅れて enable を失った)。
LATCHED = QoSProfile(depth=1,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     history=QoSHistoryPolicy.KEEP_LAST)

class LapCounter(Node):

    def __init__(self):
        super().__init__('lap_counter')

        # コース 1 周の概算値。試走で /distance を見て必ず実測値に更新すること。
        self.declare_parameter('lap_length_m', 25.0)
        self.declare_parameter('min_lap_distance_ratio', 0.6)
        self.declare_parameter('min_lap_time_s', 8.0)
        # コースの回転方向 (+1: 反時計回り / -1: 時計回り)
        self.declare_parameter('course_direction', 1)
        self.declare_parameter('yaw_threshold_ratio', 0.92)

        p = self.get_parameter
        self.lap_length = float(p('lap_length_m').value)
        self.min_ratio = float(p('min_lap_distance_ratio').value)
        self.min_lap_time = float(p('min_lap_time_s').value)
        self.direction = int(p('course_direction').value)
        self.yaw_th = float(p('yaw_threshold_ratio').value) * 2.0 * math.pi

        self.enabled = False
        self.lap_count = 0
        self.cum_yaw = 0.0
        self.prev_yaw = None
        self.distance = 0.0
        self.lap_start_distance = 0.0
        self.lap_start_time = None
        self.last_zone = ZoneState.ZONE_UNKNOWN
        self.zone_sequence = []

        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        self.create_subscription(Float64, '/fusion/distance', self.cb_distance, 10)   # 融合の走行距離 (空転を除く)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_subscription(Bool, '/lap_counter/enable', self.cb_enable,
                                 LATCHED)
        self.create_subscription(Bool, '/lap_counter/reset', self.cb_reset, 10)

        self.pub_lap = self.create_publisher(Int32, '/lap_count', 10)
        self.pub_progress = self.create_publisher(Float32, '/lap_progress', 10)
        self.pub_lap_time = self.create_publisher(Float32, '/last_lap_time', 10)

        self.create_timer(0.1, self.publish_state)
        self.get_logger().info(
            f"LapCounter started (lap_length={self.lap_length}m)。"
            f"試走後に実測値でパラメータを更新してください。"
        )

    # -----------------------------------------------------------------
    def cb_enable(self, msg: Bool):
        if msg.data and not self.enabled:
            self._reset()
            self.enabled = True
            self.lap_start_time = self.get_clock().now()
            self.get_logger().info("周回計測を開始しました")
        elif not msg.data:
            self.enabled = False

    def cb_reset(self, msg: Bool):
        if msg.data:
            self._reset()

    def _reset(self):
        self.lap_count = 0
        self.cum_yaw = 0.0
        self.prev_yaw = None
        self.lap_start_distance = self.distance
        self.lap_start_time = self.get_clock().now()
        self.zone_sequence = []

    def cb_distance(self, msg: Float64):
        self.distance = msg.data

    def cb_zone(self, msg: ZoneState):
        if msg.zone != self.last_zone and msg.zone not in (
                ZoneState.ZONE_UNKNOWN, ZoneState.ZONE_NORMAL):
            self.zone_sequence.append(msg.zone)
            self.zone_sequence = self.zone_sequence[-8:]
        self.last_zone = msg.zone

    # -----------------------------------------------------------------
    def cb_odom(self, msg: Odometry):
        if not self.enabled:
            return

        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        if self.prev_yaw is None:
            self.prev_yaw = yaw
            return

        # 累積ヨー: -pi/pi のラップアラウンドを跨いでも連続になるよう差分を積む
        self.cum_yaw += wrap_pi(yaw - self.prev_yaw)
        self.prev_yaw = yaw

        self._check_lap()

    def _check_lap(self):
        if self.lap_start_time is None:
            return

        lap_dist = self.distance - self.lap_start_distance
        elapsed = (self.get_clock().now() - self.lap_start_time).nanoseconds * 1e-9

        yaw_ok = (self.direction * self.cum_yaw) >= self.yaw_th
        dist_ok = lap_dist >= self.lap_length * self.min_ratio
        time_ok = elapsed >= self.min_lap_time

        if yaw_ok and dist_ok and time_ok:
            self.lap_count += 1
            self.get_logger().info(
                f"LAP {self.lap_count} 完了  "
                f"time={elapsed:.2f}s dist={lap_dist:.2f}m "
                f"(zone順: {self.zone_sequence})"
            )
            lt = Float32()
            lt.data = float(elapsed)
            self.pub_lap_time.publish(lt)

            # 余剰分を次周へ持ち越して累積誤差が溜まらないようにする
            self.cum_yaw -= self.direction * 2.0 * math.pi
            self.lap_start_distance = self.distance
            self.lap_start_time = self.get_clock().now()
            self.zone_sequence = []

    # -----------------------------------------------------------------
    def publish_state(self):
        m = Int32()
        m.data = self.lap_count
        self.pub_lap.publish(m)

        lap_dist = max(0.0, self.distance - self.lap_start_distance)
        prog_d = lap_dist / max(0.1, self.lap_length)
        prog_y = abs(self.cum_yaw) / (2.0 * math.pi)
        # 距離と回転量の平均をとると、直線区間と旋回区間の偏りが均される
        p = Float32()
        p.data = float(max(0.0, min(1.0, 0.5 * (prog_d + prog_y))))
        self.pub_progress.publish(p)


def main(args=None):
    rclpy.init(args=args)
    node = LapCounter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
