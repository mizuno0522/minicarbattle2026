#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
車両シミュレータ。実車なしで BT・コントローラ・アービタを検証するためのもの。

模擬する範囲:
  - 自転車モデルによる車両運動 (Tamiya TT-02 相当のホイールベース)
  - VL53L1X x2 / HC-SR04 のレイキャスト
  - RPM センサ由来の車輪距離 (低μ区間ではスリップを注入)
  - IMU (ヨーレート / ピッチ / 振動 / 横加速度)
  - カメラ由来の LaneInfo と ArrowSign と /camera/brightness

模擬しないもの:
  - 実際の画像。lane_detector を通さず LaneInfo を直接生成する。
    画像処理そのものの検証は録画データに対して lane_detector を
    単体で回すこと (docs/testing.md 参照)。

起動時は minicar_hw / minicar_localization / minicar_perception を止めて、
本ノードがそれらのトピックを肩代わりする。
"""

import math

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import Float32, Float64, Bool
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Point, TransformStamped
from tf2_ros import TransformBroadcaster

from minicar_msgs.msg import (DriveCommand, VehicleStatus, LaneInfo,
                              ArrowSign)

from course import default_course, raycast


class VehicleSim(Node):

    def __init__(self):
        super().__init__('vehicle_sim')

        self.declare_parameter('rate_hz', 100.0)
        self.declare_parameter('wheelbase_m', 0.257)      # TT-02
        self.declare_parameter('max_steer_rad', 0.42)
        self.declare_parameter('max_speed_mps', 3.0)
        self.declare_parameter('accel_time_constant', 0.35)
        self.declare_parameter('sensor_noise_m', 0.004)
        self.declare_parameter('publish_ground_truth', True)
        # 低μ区間で注入するスリップ率
        self.declare_parameter('low_mu_slip', 0.30)
        self.declare_parameter('inject_stuck_at_s', -1.0)  # 秒。負なら無効
        self.declare_parameter('stuck_duration_s', 3.0)

        p = self.get_parameter
        self.dt = 1.0 / float(p('rate_hz').value)
        self.L = float(p('wheelbase_m').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.max_speed = float(p('max_speed_mps').value)
        self.tau = float(p('accel_time_constant').value)
        self.noise = float(p('sensor_noise_m').value)
        self.low_mu_slip = float(p('low_mu_slip').value)
        self.stuck_at = float(p('inject_stuck_at_s').value)
        self.stuck_dur = float(p('stuck_duration_s').value)

        self.course = default_course()
        self.segs = self.course.wall_segments()

        # --- 車両状態 ---
        self.x, self.y = self.course.center[0]
        self.yaw = math.atan2(self.course.center[1][1] - self.course.center[0][1],
                              self.course.center[1][0] - self.course.center[0][0])
        self.v = 0.0
        self.steer = 0.0
        self.distance = 0.0
        self.sim_time = 0.0

        self.cmd_throttle = 0.0
        self.cmd_steer = 0.0
        self.armed = False

        self.rng = np.random.default_rng(0)

        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        # --- Publisher (実ノードの代替) ---
        self.pub_tof_l = self.create_publisher(Range, '/sensors/tof_left', sensor_qos)
        self.pub_tof_r = self.create_publisher(Range, '/sensors/tof_right', sensor_qos)
        self.pub_sonar = self.create_publisher(Range, '/sensors/sonar_front', sensor_qos)
        self.pub_wheel = self.create_publisher(Float32, '/sensors/wheel_distance', 10)
        self.pub_status = self.create_publisher(VehicleStatus, '/vehicle_status', 10)

        self.pub_odom = self.create_publisher(Odometry, '/odom', 20)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)
        self.pub_yaw = self.create_publisher(Float32, '/imu/yaw', 20)
        self.pub_yaw_rate = self.create_publisher(Float32, '/imu/yaw_rate', 20)
        self.pub_pitch = self.create_publisher(Float32, '/imu/pitch', 20)
        self.pub_vib = self.create_publisher(Float32, '/imu/vibration_rms', 10)
        self.pub_lat = self.create_publisher(Float32, '/imu/lateral_accel', 20)

        self.pub_lane = self.create_publisher(LaneInfo, '/lane_info', 10)
        self.pub_arrow = self.create_publisher(ArrowSign, '/arrow_sign', 10)
        self.pub_bright = self.create_publisher(Float32, '/camera/brightness', 10)
        self.pub_gs = self.create_publisher(Float32, '/perception/ground_speed', 10)

        self.tf = TransformBroadcaster(self)

        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_cmd, 10)
        self.create_subscription(Bool, '/odom/reset', self.cb_reset, 10)

        self.create_timer(self.dt, self.step)
        self.create_timer(0.05, self.publish_sensors)
        self.create_timer(0.05, self.publish_perception)

        # 矢印はスタートごとにランダムで左右が決まる (決勝仕様)
        self.arrow_dir = int(self.rng.integers(1, 3))

        self.get_logger().info(
            f"VehicleSim started. コース全長 {self.course.total_length:.2f}m, "
            f"矢印={'LEFT' if self.arrow_dir == 1 else 'RIGHT'}"
        )

    # -----------------------------------------------------------------
    def cb_cmd(self, msg: DriveCommand):
        self.cmd_throttle = msg.throttle_norm
        self.cmd_steer = msg.steer_norm
        self.armed = not msg.disarm

    def cb_reset(self, msg: Bool):
        if msg.data:
            self.distance = 0.0
            self.sim_time = 0.0

    # =================================================================
    def step(self):
        self.sim_time += self.dt

        # --- スタックを注入して脱出動作を検証する ---
        stuck = (self.stuck_at > 0.0
                 and self.stuck_at <= self.sim_time < self.stuck_at + self.stuck_dur)

        target_v = 0.0 if not self.armed else self.cmd_throttle * self.max_speed
        if stuck:
            target_v = 0.0

        self.v += (target_v - self.v) * min(1.0, self.dt / self.tau)
        self.steer = self.cmd_steer * self.max_steer

        # 自転車モデル
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw_rate = self.v / self.L * math.tan(self.steer)
        self.yaw += self.yaw_rate * self.dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

        ds_ground = self.v * self.dt

        # 低μ区間では車輪のほうが速く回る (実際のスリップと同じ向きの誤差)
        gim = self.course.gimmick_at(self.course.progress(self.x, self.y))
        slip = self.low_mu_slip if gim == 'MU_LOW' else 0.0
        if stuck:
            slip = 0.9        # 空転している状態
            ds_wheel = 0.02 * self.dt / self.dt * self.dt
        else:
            ds_wheel = ds_ground / max(1e-6, (1.0 - slip))

        self.distance += abs(ds_ground)
        self._ds_wheel_pending = ds_wheel
        self._gimmick = gim
        self._slip = slip

        self.publish_odom()

    # =================================================================
    def publish_odom(self):
        stamp = self.get_clock().now().to_msg()
        q = (math.cos(self.yaw / 2), 0.0, 0.0, math.sin(self.yaw / 2))

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = Quaternion(w=q[0], x=q[1], y=q[2], z=q[3])
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.yaw_rate
        self.pub_odom.publish(odom)

        d = Float64()
        d.data = self.distance
        self.pub_dist.publish(d)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = Quaternion(w=q[0], x=q[1], y=q[2], z=q[3])
        self.tf.sendTransform(t)

        self._pub_f(self.pub_yaw, self.yaw)
        self._pub_f(self.pub_yaw_rate, self.yaw_rate)
        self._pub_f(self.pub_lat, self.v * self.yaw_rate)

    # =================================================================
    def publish_sensors(self):
        stamp = self.get_clock().now().to_msg()

        # 左右 ToF (真横), 前方超音波
        d_l = raycast(self.segs, self.x, self.y, self.yaw + math.pi / 2, 1.3)
        d_r = raycast(self.segs, self.x, self.y, self.yaw - math.pi / 2, 1.3)
        d_f = raycast(self.segs, self.x, self.y, self.yaw, 4.0)

        self._pub_range(self.pub_tof_l, stamp, 'tof_left', d_l, 1.3)
        self._pub_range(self.pub_tof_r, stamp, 'tof_right', d_r, 1.3)
        self._pub_range(self.pub_sonar, stamp, 'sonar_front', d_f, 4.0,
                        Range.ULTRASOUND)

        ds = getattr(self, '_ds_wheel_pending', 0.0)
        self._ds_wheel_pending = 0.0
        m = Float32()
        m.data = float(ds * 5.0)   # 20Hz publish 相当にまとめる
        self.pub_wheel.publish(m)

        st = VehicleStatus()
        st.header.stamp = stamp
        st.armed = self.armed
        st.tof_left_ok = True
        st.tof_right_ok = True
        st.sonar_ok = True
        st.rpm_ok = True
        slip = getattr(self, '_slip', 0.0)
        st.wheel_speed_mps = float(self.v / max(1e-6, 1.0 - slip))
        st.link_hz = 60.0
        self.pub_status.publish(st)

        self._pub_f(self.pub_gs, self.v)

        # 振動とピッチ (ギミック連動)
        gim = getattr(self, '_gimmick', None)
        vib = 3.0 if gim == 'ROUGH' else 0.4
        pitch = 0.08 if gim == 'SLOPE' else 0.0
        self._pub_f(self.pub_vib, vib + float(self.rng.normal(0, 0.1)))
        self._pub_f(self.pub_pitch, pitch)

        bright = 25.0 if gim == 'TUNNEL' else 130.0
        if gim == 'LIGHT_DISTURB':
            bright = 130.0 + 60.0 * math.sin(self.sim_time * 6.0)
        self._pub_f(self.pub_bright, bright)

    # =================================================================
    def publish_perception(self):
        """
        コースの真値から LaneInfo を生成する。
        lane_detector の代替なので、画像処理そのものは検証されない点に注意。
        """
        stamp = self.get_clock().now().to_msg()
        gim = getattr(self, '_gimmick', None)

        lane = LaneInfo()
        lane.header.stamp = stamp
        lane.header.frame_id = 'base_link'

        # トンネル内はカメラが使えない設定にして、BT の ToF 切替を検証する
        if gim == 'TUNNEL':
            lane.valid = False
            lane.source = LaneInfo.SOURCE_RANGE
            lane.confidence = 0.0
            self.pub_lane.publish(lane)
            self._publish_arrow(stamp, gim)
            return

        s, d, psi = self.course.nearest(self.x, self.y)
        heading_err = math.atan2(math.sin(psi - self.yaw),
                                 math.cos(psi - self.yaw))

        lane.valid = True
        lane.source = LaneInfo.SOURCE_COLOR
        lane.confidence = 0.55 if gim == 'LIGHT_DISTURB' else 0.85
        lane.lookahead_m = 0.55
        lane.cross_track_error_m = float(-d)
        lane.heading_error_rad = float(heading_err)
        lane.free_distance_m = 0.9
        lane.corridor_width_m = 0.35 if gim == 'NARROW' else self.course.width
        lane.left_margin_m = float(self.course.half - d)
        lane.right_margin_m = float(self.course.half + d)

        # 前方の中心線サンプル
        pts = []
        for k in range(1, 8):
            ds = 0.12 * k
            idx = np.searchsorted(self.course.cum_len,
                                  (s + ds) % self.course.total_length)
            idx = min(idx, len(self.course.center) - 1)
            px, py = self.course.center[idx]
            dx, dy = px - self.x, py - self.y
            lx = dx * math.cos(-self.yaw) - dy * math.sin(-self.yaw)
            ly = dx * math.sin(-self.yaw) + dy * math.cos(-self.yaw)
            pts.append(Point(x=float(lx), y=float(ly), z=0.0))
        lane.centerline = pts

        if len(pts) >= 5:
            xs = np.array([p.x for p in pts])
            ys = np.array([p.y for p in pts])
            if xs.max() - xs.min() > 0.05:
                a, b, _ = np.polyfit(xs, ys, 2)
                lane.curvature_1pm = float(2 * a / (1 + b * b) ** 1.5)

        self.pub_lane.publish(lane)
        self._publish_arrow(stamp, gim)

    def _publish_arrow(self, stamp, gim):
        a = ArrowSign()
        a.header.stamp = stamp
        if gim == 'ARROW_GATE':
            a.detected = True
            a.direction = self.arrow_dir
            a.stable_direction = self.arrow_dir
            a.stable_count = 10
            a.confidence = 0.9
            a.distance_m = 2.0
        else:
            a.detected = False
            a.direction = ArrowSign.DIR_UNKNOWN
            a.stable_direction = ArrowSign.DIR_UNKNOWN
        self.pub_arrow.publish(a)

    # =================================================================
    def _pub_range(self, pub, stamp, frame, value, max_r,
                   rtype=Range.INFRARED):
        m = Range()
        m.header.stamp = stamp
        m.header.frame_id = frame
        m.radiation_type = rtype
        m.field_of_view = 0.3
        m.min_range = 0.02
        m.max_range = max_r
        noisy = value + float(self.rng.normal(0.0, self.noise))
        m.range = float('inf') if value >= max_r else float(max(0.02, noisy))
        pub.publish(m)

    def _pub_f(self, pub, value):
        m = Float32()
        m.data = float(value)
        pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
