#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IMU 姿勢推定ノード (Madgwick)。

本大会の会場は SUS 支柱・鉄骨・ステージライトが多く、地磁気は信用できない。
そのため既定では 6 軸 (ジャイロ + 加速度) のみを使い、
ヨーはジャイロ積分 + バイアス補正で求める。
ヨーのドリフトは lap_counter 側でコース形状とのマッチングにより吸収する。

追加で以下を publish する:
  /imu/yaw_rate        Float32   ヨーレート [rad/s]  (odometry が使用)
  /imu/pitch           Float32   ピッチ角 [rad]      (坂道②の検出に使用)
  /imu/vibration_rms   Float32   z軸加速度の高周波RMS (でこぼこ道⑦の検出に使用)
  /imu/lateral_accel   Float32   横加速度 [m/s^2]    (低μ路④のスリップ判定に使用)
"""

import math
from collections import deque

import numpy as np

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from geometry_msgs.msg import Quaternion
from std_msgs.msg import Float32, Bool

from madgwick import MadgwickAHRS


class ImuFilterNode(Node):

    def __init__(self):
        super().__init__('imu_filter_node')

        self.declare_parameter('beta', 0.05)
        self.declare_parameter('use_magnetometer', False)
        self.declare_parameter('vibration_window', 50)      # 0.5s @100Hz
        self.declare_parameter('vibration_hp_alpha', 0.85)  # ハイパスの係数
        self.declare_parameter('frame_id', 'imu_link')
        # 水平加速度 |a_xy| がこれを超えたサンプルだけ /imu/accel_peak に出す (BT の衝突検知用)。
        # BT は 50 Hz の /imu/data_raw を購読して最大値を取っていた (✎ 2026-09-28、CPU 対策)。
        # BT の閾値 collision_accel_th (20) より十分低く
        self.declare_parameter('accel_peak_report_mps2', 10.0)

        p = self.get_parameter
        self.use_mag = bool(p('use_magnetometer').value)
        self.frame_id = p('frame_id').value
        self.hp_alpha = float(p('vibration_hp_alpha').value)

        self.ahrs = MadgwickAHRS(sample_period=0.01, beta=float(p('beta').value))

        self.last_stamp = None
        self.mag = None
        self.is_still = False

        # 振動 RMS 用のリングバッファ (ハイパス後の z 加速度)
        self.vib_buf = deque(maxlen=int(p('vibration_window').value))
        self._az_lp = 0.0

        self.create_subscription(Imu, '/imu/data_raw', self.cb_imu, 20)
        self.create_subscription(MagneticField, '/imu/mag', self.cb_mag, 10)
        self.create_subscription(Bool, '/imu/is_still', self.cb_still, 10)

        self.pub_imu = self.create_publisher(Imu, '/imu/data', 20)
        self.pub_ori = self.create_publisher(Quaternion, '/imu/orientation', 20)
        self.pub_yaw_rate = self.create_publisher(Float32, '/imu/yaw_rate', 20)
        self.pub_yaw = self.create_publisher(Float32, '/imu/yaw', 20)
        self.pub_pitch = self.create_publisher(Float32, '/imu/pitch', 20)
        self.pub_vib = self.create_publisher(Float32, '/imu/vibration_rms', 10)
        self.pub_peak = self.create_publisher(Float32, '/imu/accel_peak', 10)
        self.peak_report = float(self.get_parameter('accel_peak_report_mps2').value)
        self.pub_lat = self.create_publisher(Float32, '/imu/lateral_accel', 20)

        self.get_logger().info(
            f"ImuFilterNode started (Madgwick, use_mag={self.use_mag})"
        )

    # -----------------------------------------------------------------
    def cb_mag(self, msg: MagneticField):
        self.mag = (msg.magnetic_field.x, msg.magnetic_field.y,
                    msg.magnetic_field.z)

    def cb_still(self, msg: Bool):
        self.is_still = bool(msg.data)

    # -----------------------------------------------------------------
    def cb_imu(self, msg: Imu):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        dt = 0.01 if self.last_stamp is None else max(1e-4, min(0.2, t - self.last_stamp))
        self.last_stamp = t

        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        a_xy = math.hypot(ax, ay)
        if a_xy > self.peak_report:
            self.pub_peak.publish(Float32(data=float(a_xy)))

        if self.use_mag and self.mag is not None:
            self.ahrs.update_marg(gx, gy, gz, ax, ay, az, *self.mag, dt=dt)
        else:
            self.ahrs.update_imu(gx, gy, gz, ax, ay, az, dt=dt)

        roll, pitch, yaw = self.ahrs.euler()
        q = self.ahrs.q

        # --- orientation 付き Imu ---
        out = Imu()
        out.header = msg.header
        out.header.frame_id = self.frame_id
        out.orientation = Quaternion(w=float(q[0]), x=float(q[1]),
                                     y=float(q[2]), z=float(q[3]))
        out.angular_velocity = msg.angular_velocity
        out.linear_acceleration = msg.linear_acceleration
        self.pub_imu.publish(out)
        self.pub_ori.publish(out.orientation)

        self._pub_f(self.pub_yaw_rate, gz)
        self._pub_f(self.pub_yaw, yaw)
        self._pub_f(self.pub_pitch, pitch)
        self._pub_f(self.pub_lat, ay)

        # --- 振動 RMS (でこぼこ道の検出) ---
        # 一次ハイパス: 重力成分と坂道による定常オフセットを除去する
        self._az_lp = self.hp_alpha * self._az_lp + (1.0 - self.hp_alpha) * az
        self.vib_buf.append(az - self._az_lp)
        if len(self.vib_buf) >= 5:
            arr = np.asarray(self.vib_buf, dtype=np.float64)
            self._pub_f(self.pub_vib, float(math.sqrt(np.mean(arr * arr))))

    def _pub_f(self, pub, value):
        m = Float32()
        m.data = float(value)
        pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ImuFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
