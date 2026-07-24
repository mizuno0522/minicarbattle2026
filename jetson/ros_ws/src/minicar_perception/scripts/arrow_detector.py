#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
矢印信号 (⑥) の左右判定。

大会仕様:
  - LED 電光掲示板 93cm x 19cm (アスペクト比 約4.9:1)
  - 黒プラダンの背面板にタイラップ固定、地上高およそ 65cm
  - 表示色は「最も薄い色」= 発光が弱い
  - 予選: 進行方向の矢印のみ / 試走会・決勝: ランダムで左右
  - 指示された側の狭い道(⑤)を通過すると +0.5周/回 のボーナス

発光が弱く色も一定でないため、固定の色閾値ではなく
「暗い背景の中で相対的に明るい細長い領域」として検出する。

左右判定は色ではなく形状で行う。矢印は
    シャフト(細い) + 矢頭(縦に高い三角)
という構造なので、列ごとの点灯画素数プロファイルのピーク位置が
矢頭 = 進行方向側になる。学習データ不要で照明色にも依存しない。

Publish:
  /arrow_sign         minicar_msgs/ArrowSign
  /arrow/debug_image  sensor_msgs/Image  (debug_view=true のとき)
"""

from collections import deque

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from minicar_msgs.msg import ArrowSign


class ArrowDetector(Node):

    def __init__(self):
        super().__init__('arrow_detector')

        # ---- 探索 ROI (画像全体に対する割合) ----
        # 標識は地上高 65cm 付近にあるので画像の上〜中央付近に写る
        self.declare_parameter('roi_top', 0.10)
        self.declare_parameter('roi_bottom', 0.70)

        # ---- 候補領域のフィルタ ----
        self.declare_parameter('min_aspect', 2.2)      # 93/19=4.9 だが斜めから見ると縮む
        self.declare_parameter('max_aspect', 9.0)
        self.declare_parameter('min_width_px', 26)
        self.declare_parameter('max_width_ratio', 0.85)
        self.declare_parameter('min_fill_ratio', 0.06)
        self.declare_parameter('max_fill_ratio', 0.75)

        # ---- 明るさ閾値 (背景に対する相対値) ----
        self.declare_parameter('bright_offset', 28.0)  # 背景中央値 + これ
        self.declare_parameter('bright_min_abs', 55.0)
        self.declare_parameter('sat_boost', True)      # 彩度も手がかりに使う

        # ---- 左右判定 ----
        self.declare_parameter('peak_margin', 0.06)    # 中心からのオフセット閾値
        self.declare_parameter('vote_window', 9)
        self.declare_parameter('vote_ratio', 0.6)

        # ---- 標識の実寸から距離を推定 ----
        self.declare_parameter('sign_width_m', 0.93)
        self.declare_parameter('focal_px', 530.0)      # camera_info があればそちら優先

        self.declare_parameter('debug_view', False)
        self.declare_parameter('process_rate_hz', 15.0)

        p = self.get_parameter
        self.roi_top = float(p('roi_top').value)
        self.roi_bottom = float(p('roi_bottom').value)
        self.min_aspect = float(p('min_aspect').value)
        self.max_aspect = float(p('max_aspect').value)
        self.min_w = int(p('min_width_px').value)
        self.max_w_ratio = float(p('max_width_ratio').value)
        self.min_fill = float(p('min_fill_ratio').value)
        self.max_fill = float(p('max_fill_ratio').value)
        self.bright_offset = float(p('bright_offset').value)
        self.bright_min = float(p('bright_min_abs').value)
        self.sat_boost = bool(p('sat_boost').value)
        self.peak_margin = float(p('peak_margin').value)
        self.vote_ratio = float(p('vote_ratio').value)
        self.sign_w_m = float(p('sign_width_m').value)
        self.focal = float(p('focal_px').value)
        self.debug_view = bool(p('debug_view').value)

        self.votes = deque(maxlen=int(p('vote_window').value))
        self.stable_dir = ArrowSign.DIR_UNKNOWN
        self.stable_count = 0

        self.bridge = CvBridge()
        self.latest = None

        img_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, '/camera/image_raw', self.cb_image, img_qos)

        self.pub = self.create_publisher(ArrowSign, '/arrow_sign', 10)
        self.pub_debug = self.create_publisher(Image, '/arrow/debug_image', 1)

        self.create_timer(1.0 / float(p('process_rate_hz').value), self.process)
        self.get_logger().info("ArrowDetector started.")

    # =================================================================
    def cb_image(self, msg: Image):
        self.latest = msg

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

        h, w = frame.shape[:2]
        y0 = int(h * self.roi_top)
        y1 = int(h * self.roi_bottom)
        roi = frame[y0:y1]

        mask = self._luminous_mask(roi)
        cand = self._find_sign(mask, roi.shape[1])

        out = ArrowSign()
        out.header = msg.header

        if cand is None:
            self.votes.append(ArrowSign.DIR_UNKNOWN)
            out.detected = False
            out.direction = ArrowSign.DIR_UNKNOWN
            out.confidence = 0.0
        else:
            x, y, bw, bh, sub = cand
            direction, conf = self._classify_direction(sub)

            self.votes.append(direction)
            out.detected = True
            out.direction = direction
            out.confidence = float(conf)
            out.distance_m = float(self.sign_w_m * self.focal / max(1.0, bw))
            cx = x + bw / 2.0
            out.bearing_rad = float(np.arctan2((w / 2.0 - cx), self.focal))

        self._update_stable()
        out.stable_direction = self.stable_dir
        out.stable_count = int(self.stable_count)
        self.pub.publish(out)

        if self.debug_view:
            self._publish_debug(frame, mask, cand, y0, out)

    # =================================================================
    def _luminous_mask(self, roi):
        """暗い背景の中で相対的に明るい (または彩度が高い) 画素を抽出する。"""
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        V = hsv[:, :, 2]
        S = hsv[:, :, 1]

        # 背景の代表輝度。標識は画面のごく一部なので中央値でよく近似できる。
        bg = float(np.median(V))
        th = max(self.bright_min, bg + self.bright_offset)
        mask = (V > th).astype(np.uint8) * 255

        if self.sat_boost:
            # 「最も薄い色」でも周囲の黒プラダンより彩度は高い
            sat_mask = ((S > 60) & (V > bg + self.bright_offset * 0.6))
            mask = cv2.bitwise_or(mask, sat_mask.astype(np.uint8) * 255)

        k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        # LED マトリクスはドットの集合なので、横につなげて 1 塊にする
        kx = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kx)
        return mask

    def _find_sign(self, mask, img_w):
        """細長い横長の連結成分を標識候補として選ぶ。"""
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        best = None
        best_score = 0.0

        for i in range(1, n):
            x, y, bw, bh, area = stats[i]
            if bw < self.min_w or bh < 4:
                continue
            if bw > img_w * self.max_w_ratio:
                continue
            aspect = bw / float(bh)
            if not (self.min_aspect <= aspect <= self.max_aspect):
                continue
            fill = area / float(bw * bh)
            if not (self.min_fill <= fill <= self.max_fill):
                continue

            # 実寸 93x19 のアスペクトに近いほど高得点
            aspect_score = np.exp(-abs(aspect - 4.9) / 3.0)
            size_score = min(1.0, bw / (img_w * 0.35))
            score = aspect_score * (0.5 + 0.5 * size_score)

            if score > best_score:
                sub = (labels[y:y + bh, x:x + bw] == i).astype(np.uint8) * 255
                best = (x, y, bw, bh, sub)
                best_score = score

        return best

    # =================================================================
    def _classify_direction(self, sub):
        """
        列ごとの点灯画素数プロファイルから矢頭の位置を求める。

        「→」なら右側に矢頭 (縦に高い) が来るのでプロファイルのピークは右寄り、
        「←」なら左寄りになる。色や輝度に一切依存しない。
        """
        h, w = sub.shape
        profile = (sub > 0).sum(axis=0).astype(np.float32)
        if profile.sum() < 1e-3:
            return ArrowSign.DIR_UNKNOWN, 0.0

        # 平滑化してドット抜けの影響を除く
        kernel = max(3, (w // 20) | 1)
        profile = cv2.GaussianBlur(profile.reshape(1, -1), (kernel, 1), 0).ravel()

        idx = np.arange(w, dtype=np.float32)
        center = (w - 1) / 2.0

        # ピーク位置 (矢頭)
        peak = float(idx[int(np.argmax(profile))])
        peak_off = (peak - center) / w

        # 左右半分の質量差 (矢頭側のほうが画素が多い)
        half = w // 2
        left_mass = float(profile[:half].sum())
        right_mass = float(profile[w - half:].sum())
        total = left_mass + right_mass
        mass_off = (right_mass - left_mass) / total if total > 1e-3 else 0.0

        # 2 つの手がかりを統合。ピーク位置を重く見る。
        score = 0.65 * peak_off + 0.35 * mass_off

        if score > self.peak_margin:
            return ArrowSign.DIR_RIGHT, min(1.0, abs(score) / 0.25)
        if score < -self.peak_margin:
            return ArrowSign.DIR_LEFT, min(1.0, abs(score) / 0.25)
        return ArrowSign.DIR_UNKNOWN, 0.0

    # =================================================================
    def _update_stable(self):
        """直近ウィンドウの多数決。誤検出 1 フレームで進路を変えないため。"""
        if len(self.votes) < self.votes.maxlen:
            return
        for d in (ArrowSign.DIR_LEFT, ArrowSign.DIR_RIGHT):
            cnt = sum(1 for v in self.votes if v == d)
            if cnt >= self.vote_ratio * len(self.votes):
                if self.stable_dir != d:
                    self.get_logger().info(
                        f"矢印確定: {'LEFT' if d == ArrowSign.DIR_LEFT else 'RIGHT'} "
                        f"({cnt}/{len(self.votes)})"
                    )
                    self.stable_count = 0
                self.stable_dir = d
                self.stable_count += 1
                return
        self.stable_dir = ArrowSign.DIR_UNKNOWN

    # =================================================================
    def _publish_debug(self, frame, mask, cand, y0, out):
        dbg = frame.copy()
        m = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        dbg[y0:y0 + mask.shape[0]] = cv2.addWeighted(
            dbg[y0:y0 + mask.shape[0]], 0.7, m, 0.3, 0)

        if cand is not None:
            x, y, bw, bh, _ = cand
            cv2.rectangle(dbg, (x, y0 + y), (x + bw, y0 + y + bh),
                          (0, 255, 255), 2)

        label = {ArrowSign.DIR_LEFT: 'LEFT',
                 ArrowSign.DIR_RIGHT: 'RIGHT'}.get(out.stable_direction, '-')
        cv2.putText(dbg, f"arrow={label} conf={out.confidence:.2f}",
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        img = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        img.header = out.header
        self.pub_debug.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = ArrowDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
