#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
走行可能コリドー検出。本システムの主センサ処理。

コースは SPF 1x4 材 (19x89mm) の赤/白ウォールとパンチカーペット床で構成される。
床の色は会場カーペット次第で変わるうえ、ライトかく乱ゾーン(③)では
7 パターンの色付き照明で見え方が激変する。そこで固定の色閾値ではなく、

  (a) 車両直前の「必ず走行可能な領域」から床色モデルを毎フレーム適応学習し、
      それとの色距離で走行可能領域を切り出す
  (b) 赤ウォール / 白ウォールを明示的に検出して (a) の結果を補強する

の 2 系統を BEV 上で組み合わせる。
照明変化には Lab の a*/b* 平面 (輝度に不変) での距離を主に使い、
L* は広めの許容幅でしか見ない。

トンネル(①)では床も壁も漆黒シートで色情報が消えるため valid=false を返し、
BT は ToF による壁沿い走行 (wall_follow_controller) へ切り替える。

副産物として BEV の位相相関から対地速度を推定して publish する。
車輪速との差が低μ路(④)のスリップ率になる。

Publish:
  /lane_info                minicar_msgs/LaneInfo
  /perception/ground_speed  std_msgs/Float32   対地速度 [m/s]
  /lane/debug_image         sensor_msgs/Image  (debug_view=true のとき)
"""

import math

import numpy as np
import cv2

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from std_msgs.msg import Float32
from ament_index_python.packages import get_package_share_directory

from minicar_msgs.msg import LaneInfo

from bev import load_bev


class LaneDetector(Node):

    def __init__(self):
        super().__init__('lane_detector')

        # ---------------- パラメータ ----------------
        self.declare_parameter('bev_file', 'bev_homography.yaml')
        self.declare_parameter('bev_near_x_m', 0.15)
        self.declare_parameter('lookahead_m', 0.55)
        self.declare_parameter('scan_rows', 24)
        self.declare_parameter('min_corridor_width_m', 0.16)

        # 床色モデル
        self.declare_parameter('floor_sample_width_m', 0.20)
        self.declare_parameter('floor_sample_depth_m', 0.22)
        self.declare_parameter('floor_ab_threshold', 14.0)   # Lab a*b* 距離
        self.declare_parameter('floor_l_threshold', 55.0)    # L* 差の許容
        self.declare_parameter('floor_model_alpha', 0.25)    # 時間方向の平滑化

        # 壁色 (HSV)。ライトかく乱下でも効くよう彩度閾値は低めに。
        self.declare_parameter('red_hue_lo', 8)
        self.declare_parameter('red_hue_hi', 172)
        self.declare_parameter('red_sat_min', 70)
        self.declare_parameter('white_sat_max', 60)
        self.declare_parameter('white_val_min', 165)

        self.declare_parameter('use_clahe', True)
        self.declare_parameter('dark_brightness_threshold', 45.0)
        self.declare_parameter('debug_view', False)
        self.declare_parameter('process_rate_hz', 20.0)
        # 対地速度 (位相相関) の採否。床に模様が無い・画面外の黒い領域が入ると、動かない模様に
        # 相関してシフト 0 (= 止まっている) を返すので、そういうフレームでは出さない
        self.declare_parameter('gs_min_texture', 4.0)       # ROI の輝度の標準偏差 (床の模様の強さ) の下限
        self.declare_parameter('gs_max_shift_frac', 0.33)   # 1 フレームのシフトの上限 (ROI の高さに対する比)
        self.declare_parameter('gs_min_response', 0.05)     # 相関の山の高さの下限

        p = self.get_parameter
        self.lookahead = float(p('lookahead_m').value)
        self.scan_rows = int(p('scan_rows').value)
        self.min_width = float(p('min_corridor_width_m').value)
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
        self.use_clahe = bool(p('use_clahe').value)
        self.dark_th = float(p('dark_brightness_threshold').value)
        self.debug_view = bool(p('debug_view').value)
        self.gs_min_tex = float(p('gs_min_texture').value)
        self.gs_max_frac = float(p('gs_max_shift_frac').value)
        self.gs_min_resp = float(p('gs_min_response').value)

        share = get_package_share_directory('minicar_perception')
        self.bev = load_bev(share, p('bev_file').value,
                            near_x_m=float(p('bev_near_x_m').value),
                            logger=self.get_logger())

        self.gs_roi, self.gs_window = self._ground_speed_roi()

        self.bridge = CvBridge()
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))

        # 床色モデル (Lab の平均)
        self.floor_lab = None
        self.prev_gray = None
        self.prev_stamp = None

        self.latest_image = None

        img_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(Image, '/camera/image_raw', self.cb_image, img_qos)

        self.pub_lane = self.create_publisher(LaneInfo, '/lane_info', 10)
        self.pub_speed = self.create_publisher(Float32, '/perception/ground_speed', 10)
        self.pub_debug = self.create_publisher(Image, '/lane/debug_image', 1)

        self.create_timer(1.0 / float(p('process_rate_hz').value), self.process)

        self.get_logger().info("LaneDetector started.")

    # =================================================================
    def cb_image(self, msg: Image):
        self.latest_image = msg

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

        # --- 照明正規化 ---
        lab = cv2.cvtColor(bev, cv2.COLOR_BGR2Lab)
        if self.use_clahe:
            l, a, b = cv2.split(lab)
            l = self.clahe.apply(l)
            lab = cv2.merge([l, a, b])

        mean_l = float(np.mean(lab[:, :, 0]))

        # --- 対地速度 (位相相関) ---
        self._estimate_ground_speed(bev, msg.header)

        out = LaneInfo()
        out.header = msg.header
        out.header.frame_id = 'base_link'
        out.lookahead_m = float(self.lookahead)

        # トンネル内は色情報が消える → ToF 走行へ委ねる
        if mean_l < self.dark_th:
            out.valid = False
            out.source = LaneInfo.SOURCE_RANGE
            out.confidence = 0.0
            self.pub_lane.publish(out)
            return

        free = self._free_space_mask(lab, bev)
        centers, widths, lefts, rights = self._scan_corridor(free)

        if len(centers) < 4:
            out.valid = False
            out.source = LaneInfo.SOURCE_EDGE
            out.confidence = 0.15
            self.pub_lane.publish(out)
            if self.debug_view:
                self._publish_debug(bev, free, [], msg.header)
            return

        self._fill_lane_info(out, centers, widths, lefts, rights)
        out.source = LaneInfo.SOURCE_COLOR
        self.pub_lane.publish(out)

        if self.debug_view:
            self._publish_debug(bev, free, centers, msg.header)

    # =================================================================
    # 走行可能領域マスク
    # =================================================================
    def _free_space_mask(self, lab, bev):
        h, w = lab.shape[:2]

        # --- 車両直前のサンプル窓 (ここは必ず走行可能) ---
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
            # 中央値のほうが、窓に壁の端が入り込んだときに引っ張られにくい
            med = np.median(sample.reshape(-1, 3), axis=0)
            if self.floor_lab is None:
                self.floor_lab = med
            else:
                self.floor_lab = ((1.0 - self.model_alpha) * self.floor_lab
                                  + self.model_alpha * med)

        if self.floor_lab is None:
            return np.zeros((h, w), np.uint8)

        L = lab[:, :, 0].astype(np.float32)
        A = lab[:, :, 1].astype(np.float32)
        B = lab[:, :, 2].astype(np.float32)

        # 色差は a*b* 平面で測る。照明の明暗で L* は動くが a*b* は比較的保たれる。
        d_ab = np.sqrt((A - self.floor_lab[1]) ** 2 + (B - self.floor_lab[2]) ** 2)
        d_l = np.abs(L - self.floor_lab[0])

        free = ((d_ab < self.ab_th) & (d_l < self.l_th)).astype(np.uint8) * 255

        # --- BEV の変換外領域 (黒縁) を除外 ---
        valid_area = (cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY) > 3).astype(np.uint8) * 255
        free = cv2.bitwise_and(free, valid_area)

        # --- ノイズ除去 ---
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        free = cv2.morphologyEx(free, cv2.MORPH_OPEN, k)
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, k)

        # --- 壁を明示的に除去 (必ずノイズ除去の後で) ---
        # ウォールは高さ 89mm しかないので、BEV では手前ほど細い線になる。
        # 先に消してしまうと CLOSE がその線を埋めてしまい、壁の向こう側の
        # 床と地続きになってコリドーが倍近くに化ける。最後に、少し太らせて
        # から引くことで「壁は必ず走行不可」を保証する。
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        red = (((H <= self.red_lo) | (H >= self.red_hi)) & (S >= self.red_sat))
        white = ((S <= self.white_sat) & (V >= self.white_val))
        wall = (red | white).astype(np.uint8) * 255
        wall = cv2.dilate(wall, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        free[wall > 0] = 0
        return free

    # =================================================================
    # 行ごとの走行可能区間スキャン
    # =================================================================
    def _scan_corridor(self, free):
        """
        画像下端から上へ走査し、各行で車両中心を含む連続した走行可能区間を求める。
        追跡起点を前の行の中心に置くことで、分岐(坂道ショートカット②)でも
        現在向かっている側の区間を継続して追える。
        """
        h, w = free.shape
        centers, widths, lefts, rights = [], [], [], []

        v_start = int(min(h - 1, self.bev.y_near - 1))
        v_end = 2
        step = max(1, (v_start - v_end) // self.scan_rows)

        seed = int(self.bev.cx)

        for v in range(v_start, v_end, -step):
            row = free[v]
            if row[seed] == 0:
                # 種が壁上に乗った → 左右に最も近い走行可能画素を探す
                nz = np.flatnonzero(row)
                if nz.size == 0:
                    break
                seed = int(nz[np.argmin(np.abs(nz - seed))])
                if row[seed] == 0:
                    break

            # 種から左右へ連続領域を伸ばす
            left = seed
            while left > 0 and row[left - 1] > 0:
                left -= 1
            right = seed
            while right < w - 1 and row[right + 1] > 0:
                right += 1

            width_m = (right - left) / self.bev.ppm
            if width_m < self.min_width:
                break

            c = 0.5 * (left + right)
            centers.append((c, v))
            widths.append(width_m)
            lefts.append(left)
            rights.append(right)
            seed = int(round(c))

        return centers, widths, lefts, rights

    # =================================================================
    def _fill_lane_info(self, out, centers, widths, lefts, rights):
        # BEV 画素 → base_link
        pts = [self.bev.px_to_base(u, v) for (u, v) in centers]
        xs = np.array([p[0] for p in pts])
        ys = np.array([p[1] for p in pts])

        out.centerline = [Point(x=float(x), y=float(y), z=0.0)
                          for x, y in zip(xs, ys)]
        out.free_distance_m = float(xs[-1])

        # --- 先行注視点での横偏差 ---
        la = min(self.lookahead, float(xs[-1]))
        y_la = float(np.interp(la, xs, ys))
        out.cross_track_error_m = y_la
        out.lookahead_m = float(la)

        # --- 方位偏差: 手前区間の傾き ---
        n_near = max(2, len(xs) // 3)
        if n_near >= 2 and (xs[n_near - 1] - xs[0]) > 1e-3:
            dy = ys[n_near - 1] - ys[0]
            dx = xs[n_near - 1] - xs[0]
            out.heading_error_rad = float(math.atan2(dy, dx))
        else:
            out.heading_error_rad = 0.0

        # --- 曲率: 2 次多項式 y = a x^2 + b x + c → k = 2a / (1+b^2)^1.5 ---
        if len(xs) >= 5:
            try:
                a, b, _ = np.polyfit(xs, ys, 2)
                out.curvature_1pm = float(2.0 * a / (1.0 + b * b) ** 1.5)
            except Exception:  # noqa: BLE001
                out.curvature_1pm = 0.0
        else:
            out.curvature_1pm = 0.0

        # --- 幅と左右余裕 (手前 1/3 の中央値) ---
        n = max(1, len(widths) // 3)
        out.corridor_width_m = float(np.median(widths[:n]))
        out.left_margin_m = float(np.median(
            [(self.bev.cx - l) / self.bev.ppm for l in lefts[:n]]))
        out.right_margin_m = float(np.median(
            [(r - self.bev.cx) / self.bev.ppm for r in rights[:n]]))

        # --- 信頼度: 見通し距離とサンプル数と幅の一貫性 ---
        depth_score = min(1.0, out.free_distance_m / 0.9)
        count_score = min(1.0, len(centers) / float(self.scan_rows))
        width_std = float(np.std(widths)) if len(widths) > 2 else 0.0
        consist_score = math.exp(-width_std / 0.15)
        out.confidence = float(0.4 * depth_score + 0.3 * count_score
                               + 0.3 * consist_score)
        out.valid = out.confidence > 0.25

    # =================================================================
    # 対地速度 (BEV の位相相関)
    # =================================================================
    def _ground_speed_roi(self):
        """位相相関に使う帯 (車体前方の中央) を、BEV の有効域 (カメラの画面内) に収める。
        画面外は黒い固定の領域で、その境目は車が動いても動かないので、入るとシフト 0 に引き寄せられる。"""
        ones = np.full((self.bev.src_h, self.bev.src_w), 255, np.uint8)
        valid = self.bev.warp(ones) > 250
        h, w = valid.shape
        y0, y1, x0, x1 = int(h * 0.35), int(h * 0.92), int(w * 0.25), int(w * 0.75)
        while y1 - y0 > 16 and not valid[y1 - 1, x0:x1].all():
            y1 -= 1                                       # 下端 (車の直前) から画面外を削る
        while x1 - x0 > 16 and not valid[y0:y1, x0:x1].all():
            x0 += 1; x1 -= 1
        if not valid[y0:y1, x0:x1].all():
            self.get_logger().warn('対地速度: 画面内に収まる帯が取れない。対地速度は出さない')
            return None, None
        self.get_logger().info(f'対地速度の帯: 行 {y0}-{y1}・列 {x0}-{x1} (BEV {w}x{h})')
        return (y0, y1, x0, x1), cv2.createHanningWindow((x1 - x0, y1 - y0), cv2.CV_32F)

    def _estimate_ground_speed(self, bev, header):
        """
        BEV は地面を正射投影した画像なので、連続フレーム間の縦方向シフト量が
        そのまま対地移動距離になる。車輪速との差が低μ路のスリップ率になる。
        床に模様が無い・相関が弱い・シフトが大きすぎるフレームでは出さない (0 を出すと
        「止まっている」と読まれ、融合の速度と滑り率を壊す)。
        """
        if self.gs_roi is None:
            return
        gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        y0, y1, x0, x1 = self.gs_roi
        roi = np.float32(gray[y0:y1, x0:x1])

        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        prev, prev_t = self.prev_gray, self.prev_stamp
        self.prev_gray = roi
        self.prev_stamp = t
        if prev is None or prev.shape != roi.shape:
            return
        dt = t - prev_t
        if not 1e-3 < dt < 0.5:
            return
        # 床の模様が弱い (一様な床・暗いトンネル) と、相関の山は雑音か固定の模様で決まる
        if float(np.std(roi)) < self.gs_min_tex or float(np.std(prev)) < self.gs_min_tex:
            return
        try:
            # 横シフトは旋回で生じるので使わない。縦シフトのみ見る。
            (_, dy), resp = cv2.phaseCorrelate(prev, roi, self.gs_window)
        except cv2.error:
            return
        if resp < self.gs_min_resp or abs(dy) > self.gs_max_frac * (y1 - y0):
            return
        # 前進すると地面模様は画像下方向 (+v) へ流れる
        m = Float32()
        m.data = float((dy / self.bev.ppm) / dt)
        self.pub_speed.publish(m)

    # =================================================================
    def _publish_debug(self, bev, free, centers, header):
        dbg = bev.copy()
        overlay = np.zeros_like(dbg)
        overlay[free > 0] = (0, 160, 0)
        dbg = cv2.addWeighted(dbg, 0.75, overlay, 0.25, 0)

        for (u, v) in centers:
            cv2.circle(dbg, (int(u), int(v)), 2, (0, 0, 255), -1)

        cv2.circle(dbg, (int(self.bev.cx), int(self.bev.y_near)), 4,
                   (255, 255, 0), -1)
        if self.floor_lab is not None:
            cv2.putText(dbg, f"floor Lab={np.round(self.floor_lab, 0)}",
                        (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        (255, 255, 255), 1)

        out = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        out.header = header
        self.pub_debug.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
