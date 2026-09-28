#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
路面状態推定 (④低μ/高μ路, ⑦でこぼこ道, ②坂道)。

スリップ率の算出には 2 つの速度が必要:
  車輪速   : RPM センサ (arduino_bridge → /vehicle_status)
  対地速度 : BEV の位相相関 (lane_detector → /perception/ground_speed)

PTFE シートの低μ路では車輪が空転して車輪速 > 対地速度になる。
この差がそのままスリップ率になり、
  - cmd_arbiter のトラクション制御
  - odometry_node の距離補正
の両方に使われる。

トンネル内など画像から対地速度が取れない場面では、
車輪速の急変 (角加速度) と横加速度の整合性による補助判定に切り替える。

人工芝 (高μ) は転がり抵抗が大きく、同じスロットルでも速度が伸びない。
指令スロットルに対する速度応答の低下として検出する。
"""

from collections import deque

import numpy as np

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node

from std_msgs.msg import Float32
from nav_msgs.msg import Odometry

from minicar_msgs.msg import SurfaceState, VehicleStatus, DriveCommand, FusionState


class SurfaceEstimator(Node):

    def __init__(self):
        super().__init__('surface_estimator')

        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('min_speed_for_slip', 0.25)   # [m/s]
        self.declare_parameter('ground_speed_timeout_s', 0.35)

        # スリップ判定
        self.declare_parameter('slip_threshold', 0.18)
        self.declare_parameter('slip_release', 0.10)         # ヒステリシス
        # これを超えるスロットル (全開加速) 中の空転は低μの判定に使わない。駆動力が路面の
        # 限界を超えた空転で、路面が滑るわけではないため (トラクション制御の仕事)。
        # 1.0 を超える値で無効 (従来どおり)。
        self.declare_parameter('slip_latch_max_throttle', 1.01)
        self.declare_parameter('slip_filter_alpha', 0.30)

        # でこぼこ道
        self.declare_parameter('rough_vibration_th', 2.2)    # [m/s^2] RMS
        self.declare_parameter('rough_release_th', 1.4)

        # 坂道
        self.declare_parameter('slope_pitch_th', 0.055)      # 約 3.2deg
        self.declare_parameter('slope_release_th', 0.030)

        # 高μ (人工芝) : 速度応答の低下
        self.declare_parameter('highmu_response_th', 0.55)
        self.declare_parameter('expected_speed_per_throttle', 2.2)  # [m/s per 1.0]

        self.declare_parameter('min_state_duration_s', 0.25)

        p = self.get_parameter
        self.min_speed = float(p('min_speed_for_slip').value)
        self.gs_timeout = float(p('ground_speed_timeout_s').value)
        self.slip_th = float(p('slip_threshold').value)
        self.slip_rel = float(p('slip_release').value)
        self.slip_max_thr = float(p('slip_latch_max_throttle').value)
        self.slip_alpha = float(p('slip_filter_alpha').value)
        self.rough_th = float(p('rough_vibration_th').value)
        self.rough_rel = float(p('rough_release_th').value)
        self.slope_th = float(p('slope_pitch_th').value)
        self.slope_rel = float(p('slope_release_th').value)
        self.highmu_th = float(p('highmu_response_th').value)
        self.k_speed = float(p('expected_speed_per_throttle').value)
        self.min_dur = float(p('min_state_duration_s').value)

        # --- 入力の保持 ---
        self.wheel_speed = 0.0
        self.ground_speed = None
        self.ground_speed_time = None
        self.vibration = 0.0
        self.pitch = 0.0
        self.lateral_accel = 0.0
        self.yaw_rate = 0.0
        self.odom_speed = 0.0
        self.throttle_cmd = 0.0

        # --- 推定状態 ---
        self.slip_filtered = 0.0
        self.slip_latched = False
        self.surface = SurfaceState.SURF_NORMAL
        self.on_slope = False
        self.state_since = self.get_clock().now()
        self.speed_hist = deque(maxlen=20)

        # --- Subscriber ---
        self.create_subscription(VehicleStatus, '/vehicle_status', self.cb_status, 10)
        self.create_subscription(Float32, '/perception/ground_speed', self.cb_gs, 10)
        # 画像の対地速度が無いときは、sensor_fusion の観測器 (IMU ＋ 車輪 ＋ LiDAR) の滑り率を使う
        self.fusion_slip = None
        self.fusion_slip_time = None
        self.fusion_v_prev = 0.0
        self.accel_long = 0.0          # 前後の加減速 [m/s^2] (融合速度の微分、平滑)
        # 加速度計のピッチは加減速を傾きと区別できない (3 m/s² ≈ 17°)。これより大きい加減速の間は
        # 坂道の判定を更新しない。sim を真値なしにしたらスタート直線が「坂道」になった (2026-09-28)
        self.declare_parameter('slope_max_accel', 0.8)
        self.slope_max_accel = float(self.get_parameter('slope_max_accel').value)
        self.create_subscription(FusionState, '/fusion/state', self.cb_fusion, 10)
        self.create_subscription(Float32, '/imu/vibration_rms', self.cb_vib, 10)
        self.create_subscription(Float32, '/imu/pitch', self.cb_pitch, 20)
        self.create_subscription(Float32, '/imu/lateral_accel', self.cb_lat, 20)
        self.create_subscription(Float32, '/imu/yaw_rate', self.cb_yawrate, 20)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_cmd, 10)

        self.pub = self.create_publisher(SurfaceState, '/surface_state', 10)
        # 滑り率など刻々と変わる値を使う 3 ノード (cmd_arbiter のトラクション制御・odometry_node・sensor_fusion)
        # 向けに毎周期出す。/surface_state は路面の種類・坂・スリップの旗が変わったときと republish_s ごと
        # (✎ 2026-09-28: 9 ノードが 20 Hz で購読していて、路面の種類しか見ない 6 ノードも毎回起こされていた)
        self.pub_fast = self.create_publisher(SurfaceState, '/surface_state/fast', 10)
        self.declare_parameter('republish_s', 0.2)
        self.republish_s = float(self.get_parameter('republish_s').value)
        self._last_key = None
        self._last_pub = 0.0
        self.create_timer(1.0 / float(p('rate_hz').value), self.update)

        self.get_logger().info("SurfaceEstimator started.")

    # -----------------------------------------------------------------
    def cb_status(self, msg: VehicleStatus):
        self.wheel_speed = msg.wheel_speed_mps

    def cb_fusion(self, msg: FusionState):
        now = self.get_clock().now()
        v = float(msg.speed_mps)
        if self.fusion_slip_time is not None:
            dt = (now - self.fusion_slip_time).nanoseconds * 1e-9
            if 1e-3 < dt < 0.5:
                a = (v - self.fusion_v_prev) / dt
                self.accel_long += 0.2 * (a - self.accel_long)
        self.fusion_v_prev = v
        self.fusion_slip = float(msg.slip_ratio)
        self.fusion_slip_time = now

    def cb_gs(self, msg: Float32):
        self.ground_speed = msg.data
        self.ground_speed_time = self.get_clock().now()

    def cb_vib(self, msg: Float32):
        self.vibration = msg.data

    def cb_pitch(self, msg: Float32):
        self.pitch = msg.data

    def cb_lat(self, msg: Float32):
        self.lateral_accel = msg.data

    def cb_yawrate(self, msg: Float32):
        self.yaw_rate = msg.data

    def cb_odom(self, msg: Odometry):
        self.odom_speed = msg.twist.twist.linear.x

    def cb_cmd(self, msg: DriveCommand):
        self.throttle_cmd = msg.throttle_norm

    # =================================================================
    def _ground_speed_fresh(self):
        if self.ground_speed is None or self.ground_speed_time is None:
            return False
        age = (self.get_clock().now() - self.ground_speed_time).nanoseconds * 1e-9
        return age < self.gs_timeout

    def _compute_slip(self):
        """
        戻り値: (slip_ratio, confidence)

        画像由来の対地速度が使えるときはそれで直接算出する。
        使えないときはヨーレートと車輪速の整合性から間接的に見る。
        """
        vw = abs(self.wheel_speed)
        if vw < self.min_speed:
            return 0.0, 0.3

        fusion_fresh = (self.fusion_slip_time is not None and
                        (self.get_clock().now() - self.fusion_slip_time).nanoseconds * 1e-9
                        < self.gs_timeout)
        # カメラの対地速度が融合速度と食い違うときは使わない (速いと位相相関が外れてほぼ 0 を出す)
        cam_ok = not fusion_fresh or abs(abs(self.ground_speed or 0.0) - abs(self.fusion_v_prev)) < 0.5
        if self._ground_speed_fresh() and cam_ok:
            vg = abs(self.ground_speed)
            slip = (vw - vg) / vw
            return float(max(0.0, min(1.0, slip))), 0.9

        # --- 画像が使えない場合: sensor_fusion の観測器の滑り率 ---
        # 以前は sim が真値の対地速度を出していたので、画像が無い構成でもトラクション制御が
        # 効いていた。真値を外すと attack で車輪が空転し続けた (2026-09-28)
        if self.fusion_slip_time is not None and \
                (self.get_clock().now() - self.fusion_slip_time).nanoseconds * 1e-9 < self.gs_timeout:
            return float(max(0.0, min(1.0, self.fusion_slip))), 0.7

        # --- それも無い場合の代替 ---
        # 旋回中に車輪速から期待される横加速度 a = v * omega と
        # IMU 実測の横加速度を比べる。空転していると実測のほうが小さくなる。
        if abs(self.yaw_rate) > 0.35 and vw > 0.4:
            a_expected = vw * abs(self.yaw_rate)
            a_measured = abs(self.lateral_accel)
            if a_expected > 0.5:
                ratio = a_measured / a_expected
                slip = max(0.0, min(1.0, 1.0 - ratio))
                return float(slip), 0.45

        return 0.0, 0.2

    def _speed_response(self):
        """スロットル指令に対する速度応答比。人工芝(高μ/高抵抗)の検出用。"""
        thr = abs(self.throttle_cmd)
        if thr < 0.25:
            return 1.0
        expected = thr * self.k_speed
        if expected < 0.2:
            return 1.0
        return float(min(2.0, abs(self.wheel_speed) / expected))

    # =================================================================
    def update(self):
        slip_raw, conf = self._compute_slip()
        self.slip_filtered += self.slip_alpha * (slip_raw - self.slip_filtered)

        # スリップ判定はヒステリシス付き (境界での高速チャタリングを防ぐ)
        if self.slip_latched:
            if self.slip_filtered < self.slip_rel:
                self.slip_latched = False
        else:
            # slip_latch_max_throttle を有効 (≤1.0) にしたときは、制動中 (スロットル負) の空転も除く
            thr_ok = (self.throttle_cmd <= self.slip_max_thr
                      and (self.slip_max_thr > 1.0 or self.throttle_cmd >= 0.0))
            if self.slip_filtered > self.slip_th and thr_ok:
                self.slip_latched = True

        # 坂道判定 (加減速中は保留)
        if abs(self.accel_long) > self.slope_max_accel:
            pass
        elif self.on_slope:
            if abs(self.pitch) < self.slope_rel:
                self.on_slope = False
        else:
            if abs(self.pitch) > self.slope_th:
                self.on_slope = True

        self.speed_hist.append(self._speed_response())
        resp = float(np.median(self.speed_hist)) if self.speed_hist else 1.0

        # --- 路面分類 (優先度順) ---
        new_surface = SurfaceState.SURF_NORMAL
        if self.vibration > self.rough_th:
            new_surface = SurfaceState.SURF_ROUGH
        elif (self.surface == SurfaceState.SURF_ROUGH
              and self.vibration > self.rough_rel):
            new_surface = SurfaceState.SURF_ROUGH   # 解除は低い閾値で
        elif self.slip_latched:
            new_surface = SurfaceState.SURF_LOW_MU
        elif resp < self.highmu_th and abs(self.throttle_cmd) > 0.3:
            new_surface = SurfaceState.SURF_HIGH_MU

        # 最短滞在時間を設けて頻繁な切替を抑える
        now = self.get_clock().now()
        if new_surface != self.surface:
            dur = (now - self.state_since).nanoseconds * 1e-9
            if dur >= self.min_dur:
                self.get_logger().info(
                    f"路面: {self._name(self.surface)} → {self._name(new_surface)} "
                    f"(slip={self.slip_filtered:.2f} vib={self.vibration:.2f} "
                    f"resp={resp:.2f})"
                )
                self.surface = new_surface
                self.state_since = now

        # --- μ 推定 (相対値) ---
        if self.surface == SurfaceState.SURF_LOW_MU:
            mu = max(0.05, 0.35 * (1.0 - self.slip_filtered))
        elif self.surface == SurfaceState.SURF_HIGH_MU:
            mu = 0.95
        elif self.surface == SurfaceState.SURF_ROUGH:
            mu = 0.6
        else:
            mu = 0.8

        msg = SurfaceState()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        msg.surface = self.surface
        msg.slip_ratio = float(self.slip_filtered)
        msg.mu_estimate = float(mu)
        msg.vibration_rms = float(self.vibration)
        msg.pitch_rad = float(self.pitch)
        msg.on_slope = bool(self.on_slope)
        msg.wheel_slip = bool(self.slip_latched)
        msg.confidence = float(conf)
        self.pub_fast.publish(msg)
        key = (msg.surface, msg.on_slope, msg.wheel_slip)
        t = now.nanoseconds * 1e-9
        if key != self._last_key or t - self._last_pub >= self.republish_s:
            self._last_key = key
            self._last_pub = t
            self.pub.publish(msg)

    @staticmethod
    def _name(s):
        return {SurfaceState.SURF_NORMAL: 'NORMAL',
                SurfaceState.SURF_LOW_MU: 'LOW_MU',
                SurfaceState.SURF_HIGH_MU: 'HIGH_MU',
                SurfaceState.SURF_ROUGH: 'ROUGH'}.get(s, '?')


def main(args=None):
    rclpy.init(args=args)
    node = SurfaceEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
