#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
デッドレコニング オドメトリ。

車輪距離 (RPM センサ) + ヨー角 (IMU) の 2 入力による推測航法。
レギュレーション上、車両位置を特定できる外部通信機器は使用不可のため、
自己位置は車載センサのみで閉じる必要がある。

低μ路(④ PTFE シート)では車輪が空転して距離が過大に出る。
surface_estimator が推定したスリップ率で距離をスケール補正する。

Publish:
  /odom                nav_msgs/Odometry
  /distance            Float64   累積走行距離 [m]
  TF odom → base_link
"""

import math

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from minicar_common import live_params
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy,
                       QoSHistoryPolicy, QoSReliabilityPolicy)
from rclpy.duration import Duration

from geometry_msgs.msg import TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float64, Bool
from tf2_ros import TransformBroadcaster

from minicar_msgs.msg import SurfaceState


def yaw_to_quat(yaw):
    return (math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5))  # (w, x, y, z)



# race_manager がレース開始時に 1 回だけ送る制御トピック用。
# 購読側も TRANSIENT_LOCAL にしないと、起動が間に合わなかったときに
# 取りこぼす (実測: lap_counter が 0.296 秒遅れて enable を失った)。
LATCHED = QoSProfile(depth=1,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     history=QoSHistoryPolicy.KEEP_LAST)

class OdometryNode(Node):

    def __init__(self):
        super().__init__('odometry_node')

        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('start_live', True)    # 目印: この版は start_x を走行中に変えられる (start.sh が見る)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('vel_time_constant', 0.12)
        self.declare_parameter('publish_tf', True)
        # 低μ路でのスリップ補正を有効にするか
        self.declare_parameter('compensate_slip', True)
        self.declare_parameter('max_slip_compensation', 0.5)

        p = self.get_parameter
        self.x0 = float(p('start_x').value)
        self.y0 = float(p('start_y').value)
        self.yaw0 = float(p('start_yaw').value)
        # スタート位置は走行中 (待機中) に変えられる。次の /odom/reset から効く (start.sh <形> <1|2|3>)
        live_params.attach(self, {
            'start_x': lambda v: setattr(self, 'x0', v),
            'start_y': lambda v: setattr(self, 'y0', v),
            'start_yaw': lambda v: setattr(self, 'yaw0', v)})
        self.tau_v = float(p('vel_time_constant').value)
        self.publish_tf = bool(p('publish_tf').value)
        self.comp_slip = bool(p('compensate_slip').value)
        self.max_slip_comp = float(p('max_slip_compensation').value)
        rate = float(p('publish_rate_hz').value)

        # --- 状態 ---
        self.x = self.x0
        self.y = self.y0
        self.yaw = self.yaw0
        self.yaw_imu = 0.0
        self.yaw_imu_offset = None
        self.yaw_rate = 0.0
        self.v = 0.0

        self.ds_pending = 0.0
        self.distance = 0.0
        self.slip_ratio = 0.0

        self.last_time = self.get_clock().now()

        # --- Subscriber ---
        self.create_subscription(Float32, '/sensors/wheel_distance', self.cb_ds, 20)
        self.create_subscription(Float32, '/imu/yaw', self.cb_yaw, 20)
        self.create_subscription(Float32, '/imu/yaw_rate', self.cb_yaw_rate, 20)
        self.create_subscription(SurfaceState, '/surface_state/fast', self.cb_surface, 10)  # 滑り率を毎周期
        self.create_subscription(Bool, '/odom/reset', self.cb_reset, LATCHED)

        # --- Publisher ---
        self.pub_odom = self.create_publisher(Odometry, '/odom', 20)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)

        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_timer(1.0 / rate, self.update)
        self.get_logger().info("OdometryNode started.")

    # -----------------------------------------------------------------
    def cb_ds(self, msg: Float32):
        self.ds_pending += msg.data

    def cb_yaw(self, msg: Float32):
        # IMU のヨーはスタート時姿勢を 0 とする相対角として扱う
        if self.yaw_imu_offset is None:
            self.yaw_imu_offset = msg.data - self.yaw0
        self.yaw_imu = msg.data - self.yaw_imu_offset

    def cb_yaw_rate(self, msg: Float32):
        self.yaw_rate = msg.data

    def cb_surface(self, msg: SurfaceState):
        self.slip_ratio = float(msg.slip_ratio)

    def cb_reset(self, msg: Bool):
        if not msg.data:
            return
        self.x, self.y = self.x0, self.y0
        self.yaw = self.yaw0
        self.yaw_imu_offset = None
        self.distance = 0.0
        self.ds_pending = 0.0
        self.v = 0.0
        self.last_time = self.get_clock().now()
        self.get_logger().info("オドメトリをリセットしました")

    # -----------------------------------------------------------------
    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return

        self.yaw = self.yaw_imu

        ds = self.ds_pending
        self.ds_pending = 0.0

        # 車輪空転による距離の過大計上を補正する。
        # slip_ratio = (車輪速 - 対地速度) / 車輪速  なので (1 - slip) を掛ける。
        if self.comp_slip and self.slip_ratio > 0.0:
            factor = 1.0 - min(self.slip_ratio, self.max_slip_comp)
            ds *= factor

        # 円弧近似 (直線近似より旋回時の誤差が小さい)
        dtheta = self.yaw_rate * dt
        if abs(dtheta) > 1e-6:
            r = ds / dtheta
            self.x += r * (math.sin(self.yaw + dtheta) - math.sin(self.yaw))
            self.y -= r * (math.cos(self.yaw + dtheta) - math.cos(self.yaw))
        else:
            self.x += ds * math.cos(self.yaw)
            self.y += ds * math.sin(self.yaw)

        self.distance += abs(ds)

        v_meas = ds / dt
        self.v += (v_meas - self.v) * min(1.0, dt / self.tau_v)

        stamp = now.to_msg()
        qw, qx, qy, qz = yaw_to_quat(self.yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = Quaternion(w=qw, x=qx, y=qy, z=qz)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.yaw_rate
        # デッドレコニングなので共分散は距離とともに増える想定値を入れておく
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.02
        self.pub_odom.publish(odom)

        d = Float64()
        d.data = self.distance
        self.pub_dist.publish(d)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = (now + Duration(seconds=0.05)).to_msg()
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = Quaternion(w=qw, x=qx, y=qy, z=qz)
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
