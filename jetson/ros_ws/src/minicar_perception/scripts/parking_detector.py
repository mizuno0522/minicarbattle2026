#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
駐車枠 (⑧) 検出。決勝ラウンドで +2周のボーナス対象。

大会仕様:
  - P1 緑 / P2 赤 / P3 青 のテープで明示 + 壁あり
  - テープ幅 5cm、駐車枠 幅50cm x 長さ約124cm
  - スタート位置と同じ番号の枠に入れること
  - 枠内・線上は OK、枠外は NG、壁への接触は OK
  - 逆走不可、バックのみ可

車幅 220mm 以内に対し枠幅 500mm なので左右余裕は片側 14cm。
テープ中心線ではなく枠の中心軸に正確に寄せる必要がある。

BEV 上で対象色のテープを抽出し、2 本の平行線として枠の中心軸を求める。
1 本しか見えない場合は、枠幅 50cm の既知寸法から中心軸を外挿する。

Publish:
  /parking_target       minicar_msgs/ParkingTarget
  /parking/debug_image  sensor_msgs/Image
"""

import math

import numpy as np
import cv2

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                       QoSDurabilityPolicy)

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import UInt8

from ament_index_python.packages import get_package_share_directory

from minicar_msgs.msg import ParkingTarget

from bev import load_bev


# HSV 範囲 (OpenCV: H 0-179, S 0-255, V 0-255)
COLOR_RANGES = {
    ParkingTarget.SLOT_P1: [((38, 70, 60), (85, 255, 255))],                  # 緑
    ParkingTarget.SLOT_P2: [((0, 90, 70), (10, 255, 255)),                    # 赤
                            ((170, 90, 70), (179, 255, 255))],
    ParkingTarget.SLOT_P3: [((95, 80, 60), (130, 255, 255))],                 # 青
}
SLOT_NAMES = {ParkingTarget.SLOT_P1: 'P1(緑)',
              ParkingTarget.SLOT_P2: 'P2(赤)',
              ParkingTarget.SLOT_P3: 'P3(青)'}



# race_manager がレース開始時に 1 回だけ送る制御トピック用。
# 購読側も TRANSIENT_LOCAL にしないと、起動が間に合わなかったときに
# 取りこぼす (実測: lap_counter が 0.296 秒遅れて enable を失った)。
LATCHED = QoSProfile(depth=1,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     history=QoSHistoryPolicy.KEEP_LAST)

class ParkingDetector(Node):

    def __init__(self):
        super().__init__('parking_detector')

        self.declare_parameter('bev_file', 'bev_homography.yaml')
        self.declare_parameter('bev_near_x_m', 0.15)

        self.declare_parameter('target_slot', 1)          # 1/2/3 (= スタートレーン)
        self.declare_parameter('slot_width_m', 0.50)
        self.declare_parameter('slot_length_m', 1.24)
        self.declare_parameter('tape_width_m', 0.05)

        self.declare_parameter('min_tape_area_px', 120)
        self.declare_parameter('min_line_length_m', 0.20)
        self.declare_parameter('smooth_alpha', 0.4)
        self.declare_parameter('vehicle_half_width_m', 0.11)   # 全幅220mm

        self.declare_parameter('debug_view', False)
        self.declare_parameter('process_rate_hz', 15.0)

        p = self.get_parameter
        self.target_slot = int(p('target_slot').value)
        self.slot_w = float(p('slot_width_m').value)
        self.slot_l = float(p('slot_length_m').value)
        self.min_area = int(p('min_tape_area_px').value)
        self.min_line_m = float(p('min_line_length_m').value)
        self.alpha = float(p('smooth_alpha').value)
        self.half_w = float(p('vehicle_half_width_m').value)
        self.debug_view = bool(p('debug_view').value)

        share = get_package_share_directory('minicar_perception')
        self.bev = load_bev(share, p('bev_file').value,
                            near_x_m=float(p('bev_near_x_m').value),
                            logger=self.get_logger())

        self.bridge = CvBridge()
        self.latest = None
        self.smoothed = None      # (x, y, yaw)

        img_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, '/camera/image_raw', self.cb_image, img_qos)
        self.create_subscription(UInt8, '/parking/target_slot', self.cb_target,
                                 LATCHED)

        self.pub = self.create_publisher(ParkingTarget, '/parking_target', 10)
        self.pub_debug = self.create_publisher(Image, '/parking/debug_image', 1)

        self.create_timer(1.0 / float(p('process_rate_hz').value), self.process)
        self.get_logger().info(
            f"ParkingDetector started (target={SLOT_NAMES.get(self.target_slot, '?')})"
        )

    # -----------------------------------------------------------------
    def cb_image(self, msg: Image):
        self.latest = msg

    def cb_target(self, msg: UInt8):
        if msg.data in COLOR_RANGES:
            self.target_slot = int(msg.data)
            self.smoothed = None
            self.get_logger().info(
                f"駐車目標を {SLOT_NAMES[self.target_slot]} に設定")

    # =================================================================
    def process(self):
        msg = self.latest
        if msg is None:
            return
        self.latest = None

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"画像変換失敗: {e}", throttle_duration_sec=2.0)
            return

        bev = self.bev.warp(frame)
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)

        out = ParkingTarget()
        out.header = msg.header
        out.header.frame_id = 'base_link'
        out.target_slot = self.target_slot

        mask = self._color_mask(hsv, self.target_slot)
        lines = self._extract_tape_lines(mask)

        result = self._estimate_slot(lines)
        if result is None:
            out.detected = False
            out.confidence = 0.0
        else:
            x, y, yaw, conf = result
            if self.smoothed is None:
                self.smoothed = np.array([x, y, yaw])
            else:
                # yaw は角度なので差分をラップしてから平滑化する
                dyaw = math.atan2(math.sin(yaw - self.smoothed[2]),
                                  math.cos(yaw - self.smoothed[2]))
                self.smoothed[0] += self.alpha * (x - self.smoothed[0])
                self.smoothed[1] += self.alpha * (y - self.smoothed[1])
                self.smoothed[2] += self.alpha * dyaw

            out.detected = True
            out.detected_slot = self.target_slot
            out.x_m = float(self.smoothed[0])
            out.y_m = float(self.smoothed[1])
            out.yaw_rad = float(self.smoothed[2])
            out.confidence = float(conf)
            out.alignment_error_m = float(abs(self.smoothed[1]))
            # 枠幅 50cm / 車幅 22cm → 片側余裕 14cm。線上も可なので判定はやや甘めに。
            out.inside_slot = bool(
                abs(self.smoothed[1]) + self.half_w
                <= self.slot_w / 2.0 + 0.03
                and abs(self.smoothed[0]) < self.slot_l / 2.0
            )

        self.pub.publish(out)

        if self.debug_view:
            self._publish_debug(bev, mask, lines, out)

    # =================================================================
    def _color_mask(self, hsv, slot):
        mask = None
        for lo, hi in COLOR_RANGES.get(slot, []):
            m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        if mask is None:
            return np.zeros(hsv.shape[:2], np.uint8)

        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        return mask

    def _extract_tape_lines(self, mask):
        """
        テープの連結成分を直線として近似し、(中点x, 中点y, 方位) [base_link] を返す。
        """
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, 8)
        lines = []
        for i in range(1, n):
            area = stats[i, cv2.CC_STAT_AREA]
            if area < self.min_area:
                continue

            pts = np.column_stack(np.where(labels == i))  # (row, col)
            if pts.shape[0] < 20:
                continue

            # PCA で主軸を求める (minAreaRect より短いテープ片に強い)
            uv = np.column_stack([pts[:, 1], pts[:, 0]]).astype(np.float32)
            mean = uv.mean(axis=0)
            centered = uv - mean
            cov = np.cov(centered.T)
            evals, evecs = np.linalg.eigh(cov)
            major = evecs[:, np.argmax(evals)]
            length_px = 4.0 * math.sqrt(max(evals))
            if length_px / self.bev.ppm < self.min_line_m:
                continue

            cx_m, cy_m = self.bev.px_to_base(mean[0], mean[1])
            # BEV の主軸ベクトル (du, dv) を base_link の (dx, dy) に変換
            dx = -major[1] / self.bev.ppm
            dy = -major[0] / self.bev.ppm
            yaw = math.atan2(dy, dx)
            # 方位は 180 度の不定性があるので前方向 (+x) に正規化
            if abs(yaw) > math.pi / 2.0:
                yaw = math.atan2(-dy, -dx)

            lines.append((cx_m, cy_m, yaw, length_px / self.bev.ppm))

        return lines

    def _estimate_slot(self, lines):
        """
        テープ線から枠中心軸を推定する。
        戻り値: (x, y, yaw, confidence) いずれも base_link 基準。
        """
        if not lines:
            return None

        # 進行方向におおむね平行な線だけを枠の側線候補とする
        side = [l for l in lines if abs(l[2]) < math.radians(50)]
        if not side:
            return None

        side.sort(key=lambda l: l[1])   # y (左方向が正) でソート

        # --- 2 本の平行線が枠幅ぶん離れていればそれが左右の側線 ---
        best_pair = None
        for i in range(len(side)):
            for j in range(i + 1, len(side)):
                gap = abs(side[j][1] - side[i][1])
                if abs(gap - self.slot_w) < 0.14:
                    ang_diff = abs(math.atan2(
                        math.sin(side[j][2] - side[i][2]),
                        math.cos(side[j][2] - side[i][2])))
                    if ang_diff < math.radians(20):
                        score = (1.0 - abs(gap - self.slot_w) / 0.14) * \
                                (1.0 - ang_diff / math.radians(20))
                        if best_pair is None or score > best_pair[0]:
                            best_pair = (score, side[i], side[j])

        if best_pair is not None:
            _, a, b = best_pair
            x = 0.5 * (a[0] + b[0])
            y = 0.5 * (a[1] + b[1])
            yaw = math.atan2(0.5 * (math.sin(a[2]) + math.sin(b[2])),
                             0.5 * (math.cos(a[2]) + math.cos(b[2])))
            return x, y, yaw, 0.9

        # --- 1 本しか見えない場合: 枠幅の半分だけ内側へ外挿する ---
        # どちら側の線かは、車両中心からの符号で判断する。
        longest = max(side, key=lambda l: l[3])
        x, y, yaw, _ = longest
        offset = -math.copysign(self.slot_w / 2.0, y)
        return x, y + offset, yaw, 0.45

    # =================================================================
    def _publish_debug(self, bev, mask, lines, out):
        dbg = bev.copy()
        dbg[mask > 0] = (0, 255, 255)

        for (x, y, yaw, _) in lines:
            u, v = self.bev.base_to_px(x, y)
            cv2.circle(dbg, (int(u), int(v)), 3, (255, 0, 255), -1)

        if out.detected:
            u, v = self.bev.base_to_px(out.x_m, out.y_m)
            cv2.circle(dbg, (int(u), int(v)), 6, (0, 0, 255), 2)
            u2, v2 = self.bev.base_to_px(
                out.x_m + 0.2 * math.cos(out.yaw_rad),
                out.y_m + 0.2 * math.sin(out.yaw_rad))
            cv2.line(dbg, (int(u), int(v)), (int(u2), int(v2)), (0, 0, 255), 2)

        cv2.putText(dbg,
                    f"{SLOT_NAMES.get(self.target_slot, '?')} "
                    f"det={out.detected} in={out.inside_slot}",
                    (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)

        img = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        img.header = out.header
        self.pub_debug.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = ParkingDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
