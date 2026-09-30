#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
他車検出。決勝ラウンド (3台同時走行) の回避・追い越しのための知覚。

検出方針 (魚眼カメラ主軸 + 測距で裏取り):
  1. lane_detector と同じ要領で BEV 上に床色モデルを適応学習し、
     走行可能領域を求める。
  2. コリドー (走行可能な帯) の内側に現れた「床でも壁でもない島」を
     他車候補とする。壁は色で、コース外は BEV 変換外領域で既に除外されるので、
     コリドーの真ん中に穴を空ける塊 = 前を走る車、という素直な理屈で拾える。
  3. その塊までの距離を前方 HC-SR04 / 左右 VL53L0X で裏取りする。
     カメラの塊と測距が一致したときだけ detected=true とし、
     ギミックの影や照明を他車と誤認するのを防ぐ。
  4. 塊の左右の空き (gap) を測り、追い越し可否の材料にする。
  5. 距離の時間変化 + 自車速から接近速度・他車の対地速度を推定する。

予選ラウンド (1台走行) では他車は現れないので detected は常に false。
BehaviorTree 側も決勝モードのときだけ他車枝を有効化する。

Publish:
  /opponent_info          minicar_msgs/OpponentInfo
  /opponent/debug_image   sensor_msgs/Image  (debug_view=true のとき)
"""

import math
from collections import deque

import numpy as np
import cv2

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image, Range
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory

from minicar_msgs.msg import OpponentInfo, LaneInfo

from bev import load_bev


class OpponentDetector(Node):

    def __init__(self):
        super().__init__('opponent_detector')

        # ---------------- パラメータ ----------------
        self.declare_parameter('bev_file', 'bev_homography.yaml')
        self.declare_parameter('bev_near_x_m', 0.15)

        # 床色モデル (lane_detector と同じ考え方)
        self.declare_parameter('floor_sample_width_m', 0.20)
        self.declare_parameter('floor_sample_depth_m', 0.22)
        self.declare_parameter('floor_ab_threshold', 14.0)
        self.declare_parameter('floor_l_threshold', 55.0)
        self.declare_parameter('floor_model_alpha', 0.25)

        # 壁色 (床マスクから壁を除くため。lane_detector と揃える)
        self.declare_parameter('red_hue_lo', 8)
        self.declare_parameter('red_hue_hi', 172)
        self.declare_parameter('red_sat_min', 70)
        self.declare_parameter('white_sat_max', 60)
        self.declare_parameter('white_val_min', 165)

        # 他車候補の条件
        self.declare_parameter('min_blob_area_px', 180)
        self.declare_parameter('min_blob_width_m', 0.06)
        self.declare_parameter('max_detect_distance_m', 1.2)
        self.declare_parameter('corridor_margin_m', 0.03)   # 島とみなす壁からの離れ

        # 測距による裏取り
        self.declare_parameter('range_confirm_tol_m', 0.22)
        self.declare_parameter('require_range_confirm', True)

        # 時間フィルタ
        self.declare_parameter('vote_window', 6)
        self.declare_parameter('vote_ratio', 0.5)
        self.declare_parameter('distance_lpf_alpha', 0.5)

        self.declare_parameter('debug_view', False)
        self.declare_parameter('process_rate_hz', 15.0)

        p = self.get_parameter
        self.fs_w = float(p('floor_sample_width_m').value)
        self.fs_d = float(p('floor_sample_depth_m').value)
        self.ab_th = float(p('floor_ab_threshold').value)
        self.l_th = float(p('floor_l_threshold').value)
        self.model_alpha = float(p('floor_model_alpha').value)
        self.red_lo = int(p('red_hue_lo').value)
        self.red_hi = int(p('red_hue_hi').value)
        self.red_sat = int(p('red_sat_min').value)
        self.white_sat = int(p('white_sat_max').value)
        self.white_val = int(p('white_val_min').value)
        self.min_area = int(p('min_blob_area_px').value)
        self.min_blob_w = float(p('min_blob_width_m').value)
        self.max_dist = float(p('max_detect_distance_m').value)
        self.corr_margin = float(p('corridor_margin_m').value)
        self.range_tol = float(p('range_confirm_tol_m').value)
        self.require_range = bool(p('require_range_confirm').value)
        self.vote_ratio = float(p('vote_ratio').value)
        self.dist_alpha = float(p('distance_lpf_alpha').value)
        self.debug_view = bool(p('debug_view').value)

        share = get_package_share_directory('minicar_perception')
        self.bev = load_bev(share, p('bev_file').value,
                            near_x_m=float(p('bev_near_x_m').value),
                            logger=self.get_logger())

        self.bridge = CvBridge()
        self.floor_lab = None

        # --- 入力の保持 ---
        self.latest_image = None
        self.lane = None
        self.front_dist = float('inf')
        self.tof_l = float('inf')
        self.tof_r = float('inf')
        self.own_speed = 0.0

        # --- 検出履歴 ---
        self.votes = deque(maxlen=int(p('vote_window').value))
        self.stable = False
        self.stable_count = 0
        self.filt_dist = None
        self.prev_dist = None
        self.prev_time = None

        img_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        # センサ (ToF / 超音波) は実機ドライバに合わせ BEST_EFFORT で購読する
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(Image, '/camera/image_raw', self.cb_image, img_qos)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(Range, '/sensors/sonar_front', self.cb_front, sensor_qos)
        self.create_subscription(Range, '/sensors/tof_left', self.cb_tof_l, sensor_qos)
        self.create_subscription(Range, '/sensors/tof_right', self.cb_tof_r, sensor_qos)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)

        self.pub = self.create_publisher(OpponentInfo, '/opponent_info', 10)
        self.pub_debug = self.create_publisher(Image, '/opponent/debug_image', 1)

        self.create_timer(1.0 / float(p('process_rate_hz').value), self.process)
        self.get_logger().info("OpponentDetector started.")

    # -----------------------------------------------------------------
    def cb_image(self, msg: Image):
        self.latest_image = msg

    def cb_lane(self, msg: LaneInfo):
        self.lane = msg

    def cb_front(self, msg: Range):
        self.front_dist = msg.range

    def cb_tof_l(self, msg: Range):
        self.tof_l = msg.range

    def cb_tof_r(self, msg: Range):
        self.tof_r = msg.range

    def cb_odom(self, msg: Odometry):
        self.own_speed = msg.twist.twist.linear.x

    # =================================================================
    def process(self):
        msg = self.latest_image
        if msg is None:
            return
        self.latest_image = None

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"画像変換失敗: {e}", throttle_duration_sec=2.0)
            return

        bev = self.bev.warp(frame)
        free = self._free_space_mask(bev)
        blob = self._find_obstacle_blob(free)

        out = OpponentInfo()
        out.header = msg.header
        out.header.frame_id = 'base_link'

        detected = False
        if blob is not None:
            info = self._measure_blob(blob, free)
            if info is not None and self._confirm_with_range(info):
                detected = True
                self._fill(out, info)

        self.votes.append(detected)
        self._update_stable()
        out.stable_detected = self.stable
        out.stable_count = int(self.stable_count)
        if not detected:
            out.detected = False
            self.prev_dist = None
        self.pub.publish(out)

        if self.debug_view:
            self._publish_debug(bev, free, blob, out)

    # =================================================================
    # 床色マスク (lane_detector と同一ロジック)
    # =================================================================
    def _free_space_mask(self, bev):
        lab = cv2.cvtColor(bev, cv2.COLOR_BGR2Lab)
        h, w = lab.shape[:2]

        x0 = self.bev.near_x_m + 0.02
        x1 = x0 + self.fs_d
        v1 = self.bev.x_to_row(x0)
        v0 = self.bev.x_to_row(x1)
        du = int(self.fs_w * self.bev.ppm / 2.0)
        u0 = int(max(0, self.bev.cx - du))
        u1 = int(min(w, self.bev.cx + du))
        v0 = int(max(0, min(h - 1, v0)))
        v1 = int(max(0, min(h, v1)))

        sample = lab[v0:v1, u0:u1]
        if sample.size > 0:
            med = np.median(sample.reshape(-1, 3), axis=0)
            self.floor_lab = med if self.floor_lab is None else \
                (1.0 - self.model_alpha) * self.floor_lab + self.model_alpha * med
        if self.floor_lab is None:
            return np.zeros((h, w), np.uint8)

        A = lab[:, :, 1].astype(np.float32)
        B = lab[:, :, 2].astype(np.float32)
        L = lab[:, :, 0].astype(np.float32)
        d_ab = np.sqrt((A - self.floor_lab[1]) ** 2 + (B - self.floor_lab[2]) ** 2)
        d_l = np.abs(L - self.floor_lab[0])
        free = ((d_ab < self.ab_th) & (d_l < self.l_th)).astype(np.uint8) * 255

        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        red = (((H <= self.red_lo) | (H >= self.red_hi)) & (S >= self.red_sat))
        white = ((S <= self.white_sat) & (V >= self.white_val))
        free[(red | white)] = 0

        valid = (cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY) > 3).astype(np.uint8) * 255
        free = cv2.bitwise_and(free, valid)

        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        free = cv2.morphologyEx(free, cv2.MORPH_OPEN, k)
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, k)
        return free

    # =================================================================
    # コリドー内の「島」= 他車候補
    # =================================================================
    def _find_obstacle_blob(self, free):
        """
        各行でコリドー (中心を含む走行可能区間) を求め、その内側にある
        非走行可能画素を「障害物」とする。障害物マスクの最大連結成分が
        コリドーの真ん中に浮いていれば他車候補として返す。
        """
        h, w = free.shape
        obstacle = np.zeros((h, w), np.uint8)

        margin_px = int(self.corr_margin * self.bev.ppm)
        cx = int(self.bev.cx)

        for v in range(h - 1, 0, -1):
            row = free[v]
            nz = np.flatnonzero(row)
            if nz.size == 0:
                continue
            # 中心を含む連続区間を求める
            seed = cx
            if row[seed] == 0:
                seed = int(nz[np.argmin(np.abs(nz - seed))])
            left = seed
            while left > 0 and row[left - 1] > 0:
                left -= 1
            right = seed
            while right < w - 1 and row[right + 1] > 0:
                right += 1
            # コリドー内側 (両壁から margin 離れた範囲) の非走行可能画素
            il = left + margin_px
            ir = right - margin_px
            if ir - il < 3:
                continue
            seg = free[v, il:ir]
            hole = (seg == 0)
            if hole.any():
                obstacle[v, il:ir][hole] = 255

        # ノイズ除去
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        obstacle = cv2.morphologyEx(obstacle, cv2.MORPH_OPEN, k)
        obstacle = cv2.morphologyEx(obstacle, cv2.MORPH_CLOSE,
                                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 7)))

        n, labels, stats, cents = cv2.connectedComponentsWithStats(obstacle, 8)
        best = None
        best_area = 0
        for i in range(1, n):
            area = stats[i, cv2.CC_STAT_AREA]
            if area < self.min_area:
                continue
            bw = stats[i, cv2.CC_STAT_WIDTH]
            if bw / self.bev.ppm < self.min_blob_w:
                continue
            if area > best_area:
                best_area = area
                best = (i, labels, stats[i], cents[i])
        return best

    def _measure_blob(self, blob, free):
        i, labels, stat, cent = blob
        x, y, bw, bh, area = stat
        cu, cv_ = cent

        # 最も近い (画像下端に近い = 車両に近い) 行
        v_near = y + bh - 1
        dist = self.bev.row_to_x(v_near)
        if dist > self.max_dist or dist < self.bev.near_x_m:
            return None

        cx_m, cy_m = self.bev.px_to_base(cu, v_near)
        width_m = bw / self.bev.ppm
        bearing = math.atan2(cy_m, max(0.05, cx_m))

        # 塊の左右の空き: その行のコリドー端と塊端の距離
        row = free[int(min(free.shape[0] - 1, v_near))]
        nz = np.flatnonzero(row)
        if nz.size:
            corridor_left = int(nz.min())
            corridor_right = int(nz.max())
        else:
            corridor_left, corridor_right = x, x + bw
        gap_left = max(0.0, (x - corridor_left)) / self.bev.ppm
        gap_right = max(0.0, (corridor_right - (x + bw))) / self.bev.ppm

        return {
            'distance': float(dist),
            'lateral': float(cy_m),
            'bearing': float(bearing),
            'width': float(width_m),
            'gap_left': float(gap_left),
            'gap_right': float(gap_right),
            'bbox': (int(x), int(y), int(bw), int(bh)),
        }

    # =================================================================
    def _confirm_with_range(self, info):
        """カメラの塊を測距で裏取りする。"""
        if not self.require_range:
            return True
        d_cam = info['distance']

        # 正面寄り → 前方超音波で確認
        if abs(info['lateral']) < 0.12 and math.isfinite(self.front_dist):
            if abs(self.front_dist - d_cam) < self.range_tol:
                return True
        # 左寄り → 左 ToF、右寄り → 右 ToF
        if info['lateral'] > 0.06 and math.isfinite(self.tof_l):
            if self.tof_l < d_cam + self.range_tol:
                return True
        if info['lateral'] < -0.06 and math.isfinite(self.tof_r):
            if self.tof_r < d_cam + self.range_tol:
                return True
        # 近距離では超音波が最短反射を返すので、正面でなくても近ければ許容
        if math.isfinite(self.front_dist) and self.front_dist < d_cam + self.range_tol:
            return True
        return False

    def _fill(self, out, info):
        out.detected = True
        out.confidence = 0.8

        # 距離の平滑化と接近速度
        d = info['distance']
        self.filt_dist = d if self.filt_dist is None else \
            (1 - self.dist_alpha) * self.filt_dist + self.dist_alpha * d
        now = self.get_clock().now()
        closing = 0.0
        if self.prev_dist is not None and self.prev_time is not None:
            dt = (now - self.prev_time).nanoseconds * 1e-9
            if 1e-3 < dt < 1.0:
                closing = (self.prev_dist - self.filt_dist) / dt   # +で接近
        self.prev_dist = self.filt_dist
        self.prev_time = now

        out.distance_m = float(self.filt_dist)
        out.bearing_rad = float(info['bearing'])
        out.lateral_offset_m = float(info['lateral'])
        out.opponent_width_m = float(info['width'])
        out.gap_left_m = float(info['gap_left'])
        out.gap_right_m = float(info['gap_right'])
        out.closing_speed_mps = float(closing)
        out.rel_speed_mps = float(self.own_speed - closing)

        if info['lateral'] > 0.06:
            out.rel_position = OpponentInfo.RELPOS_LEFT
        elif info['lateral'] < -0.06:
            out.rel_position = OpponentInfo.RELPOS_RIGHT
        else:
            out.rel_position = OpponentInfo.RELPOS_AHEAD

    def _update_stable(self):
        if len(self.votes) < self.votes.maxlen:
            self.stable = False
            return
        cnt = sum(1 for v in self.votes if v)
        new_stable = cnt >= self.vote_ratio * len(self.votes)
        if new_stable and not self.stable:
            self.stable_count = 0
        self.stable = new_stable
        self.stable_count = self.stable_count + 1 if new_stable else 0

    # =================================================================
    def _publish_debug(self, bev, free, blob, out):
        dbg = bev.copy()
        overlay = np.zeros_like(dbg)
        overlay[free > 0] = (0, 120, 0)
        dbg = cv2.addWeighted(dbg, 0.8, overlay, 0.2, 0)
        if blob is not None:
            x, y, bw, bh, _ = blob[2]
            color = (0, 0, 255) if out.detected else (0, 200, 255)
            cv2.rectangle(dbg, (x, y), (x + bw, y + bh), color, 2)
        cv2.putText(dbg,
                    f"opp det={out.detected} d={out.distance_m:.2f} "
                    f"close={out.closing_speed_mps:+.2f}",
                    (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        img = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        img.header = out.header
        self.pub_debug.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = OpponentDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
