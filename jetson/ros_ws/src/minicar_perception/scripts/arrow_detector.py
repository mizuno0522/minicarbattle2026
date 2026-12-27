#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
矢印信号 (⑥) の方向判定。

大会仕様 (parking-signal 資料):
  - LED 電光掲示板 93cm x 19cm、地上高およそ 65cm、黒プラダン背面
  - 方向は「色」で符号化される:
        左  = 青 (資料によりシアン)    / 矢頭は左向き
        右  = 紫 (資料によりマゼンタ)  / 矢頭は右向き
        中  = 緑 (資料によりイエロー)  / 上向き矢印 (直進。予選はこれだけ)
    ✎ 2026-12-27: コース・レギュレーション △3 p.30 の写真は青・紫・緑。実車の映像でも「中」は緑。
      以前の parking-signal 資料の色 (シアン・マゼンタ・イエロー) も読めるように、色相の範囲を両方に広げた
  - 濃淡は可変 (「最も薄い色」〜「最も濃い色」) だが【色相 (Hue)】は不変。
  - 予選: 進行方向の矢印のみ / 試走・決勝: ランダムで左右
  - 指示された側の狭い道(⑤)を通過すると +0.5周/回 (決勝のみ)

判定方針:
  1. 暗背景の中で相対的に明るい細長い領域として LED 標識を locate する。
  2. その領域の【色相】で方向を決める (明るさに不変で最も堅牢)。
  3. 矢頭の形状 (左右どちらに尖るか) で裏取りし confidence を補正する。

ArrowSign.msg は UNKNOWN/LEFT/RIGHT のみ。中(直進)は内部コード
D_CENTER=3 として publish する (uint8 なので値は載る)。BT の SetGateDirection は
LEFT/RIGHT 以外を offset=0=直進として扱うため、msg 定数の追加は必須ではない。

Publish:
  /arrow_sign         minicar_msgs/ArrowSign
  /arrow/debug_image  sensor_msgs/Image  (debug_view=true のとき)
"""

from collections import deque

import numpy as np
import cv2

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from minicar_msgs.msg import ArrowSign


# 方向コード。UNKNOWN/LEFT/RIGHT は ArrowSign と一致。
# CENTER(直進=緑) は将来 ArrowSign に DIR_CENTER=3 を足すまで内部コード。
D_UNKNOWN, D_LEFT, D_RIGHT, D_CENTER = 0, 1, 2, 3

# 色相帯 (OpenCV HSV, H:0-179)。左=シアン〜青 / 右=紫〜マゼンタ / 中=イエロー・緑。
# 芝 (H30〜45)・緑のテープ (H80〜90)・青いマット (H95〜115) と色が重なるので、色だけでは決めず、
# 標識が黒い板に囲まれていること (sign_surround_dark) も条件にする。
DEFAULT_HUE_BANDS = {
    'yellow':  (18, 40),    # → CENTER (直進)
    'green':   (45, 80),    # → CENTER (直進)
    'blue':    (83, 118),   # → LEFT
    'purple':  (122, 166),  # → RIGHT
}
_COLOR_TO_DIR = {'blue': D_LEFT, 'purple': D_RIGHT, 'yellow': D_CENTER, 'green': D_CENTER}
_DIR_NAME = {D_UNKNOWN: '-', D_LEFT: 'LEFT', D_RIGHT: 'RIGHT', D_CENTER: 'CENTER'}


def classify_arrow_color(color_bgr, lit_mask=None,
                         sat_min=70, val_min=70, min_lit=40, margin=0.45,
                         hue_bands=DEFAULT_HUE_BANDS):
    """
    矢印LED標識の【色相】から方向を判定する純関数 (ROS 非依存・単体テスト可)。

    color_bgr : 標識領域の BGR 画像
    lit_mask  : 点灯画素マスク (省略時は彩度・明度で自動)
    戻り値    : (direction, confidence, counts)
    """
    hsv = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2HSV)
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    lit = (S >= sat_min) & (V >= val_min)
    if lit_mask is not None:
        lit &= (lit_mask > 0)

    counts = {}
    for name, (lo, hi) in hue_bands.items():
        counts[name] = int(np.count_nonzero(lit & (H >= lo) & (H <= hi)))

    total = sum(counts.values())
    if total < min_lit:
        return D_UNKNOWN, 0.0, counts

    winner = max(counts, key=counts.get)
    frac = counts[winner] / float(total)
    if frac < margin:
        # 複数色が拮抗 → 判定保留
        return D_UNKNOWN, float(frac), counts
    return _COLOR_TO_DIR[winner], float(frac), counts


def sign_surround_dark(img_bgr, x, y, w, h, ratio=0.62, frac=0.7, sat_max=110):
    """
    標識の候補 (点灯部の外接矩形) のまわりが、黒い掲示板らしく暗いか。
    芝・マット・赤い壁は、まわりにも同じ明るさの面が続くのでここで落ちる。
    """
    H, W = img_bgr.shape[:2]
    px, py = max(2, int(round(w * 0.06))), max(2, int(round(h * 0.18)))
    x0, x1, y0, y1 = max(0, x - px), min(W, x + w + px), max(0, y - py), min(H, y + h + py)
    hsv = cv2.cvtColor(img_bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    ring = np.ones(hsv.shape[:2], bool)
    ring[y - y0:y - y0 + h, x - x0:x - x0 + w] = False
    if np.count_nonzero(ring) < 12:
        return False
    inner = hsv[y - y0:y - y0 + h, x - x0:x - x0 + w]
    lit = float(np.percentile(inner[:, :, 2], 85))
    v, s = hsv[:, :, 2][ring].astype(np.float32), hsv[:, :, 1][ring]
    return bool(np.mean((v < ratio * lit) & ((s < sat_max) | (v < 60))) >= frac)


def arrow_shape_side(lit_mask):
    """
    点灯マスクから矢頭の左右を推定 (色判定の裏取り用)。
    列ごとの点灯高さのピークが右寄りなら右、左寄りなら左。
    戻り値: D_LEFT / D_RIGHT / D_UNKNOWN と正規化スコア。
    """
    h, w = lit_mask.shape[:2]
    profile = (lit_mask > 0).sum(axis=0).astype(np.float32)
    if profile.sum() < 1e-3 or w < 4:
        return D_UNKNOWN, 0.0
    kernel = max(3, (w // 20) | 1)
    profile = cv2.GaussianBlur(profile.reshape(1, -1), (kernel, 1), 0).ravel()
    center = (w - 1) / 2.0
    peak = float(np.argmax(profile))
    peak_off = (peak - center) / w
    half = w // 2
    mass_off = (profile[w - half:].sum() - profile[:half].sum()) / (profile.sum())
    score = 0.65 * peak_off + 0.35 * float(mass_off)
    if score > 0.05:
        return D_RIGHT, score
    if score < -0.05:
        return D_LEFT, score
    return D_UNKNOWN, score


class ArrowDetector(Node):

    def __init__(self):
        super().__init__('arrow_detector')

        # ---- 探索 ROI (画像全体に対する割合) ----
        # 標識は床から約 40〜60cm、カメラは低いので画面のかなり上に写る → 上端は0
        self.declare_parameter('roi_top', 0.0)
        self.declare_parameter('roi_bottom', 0.70)
        # 標識は板の上端より高いので必ず水平線より上に写る。下端がこの割合より下の候補 (芝・マット) は捨てる。
        # 値はカメラの角度で決まる: 高さ 0.12 m・下向き 12 度・上 10% 切り落としで、水平線は約 0.35。角度を変えたら直す
        self.declare_parameter('sign_bottom_max', 0.42)

        # ---- 候補領域のフィルタ ----
        self.declare_parameter('min_aspect', 2.2)      # 93/19=4.9、斜めから見ると縮む
        self.declare_parameter('max_aspect', 9.0)
        self.declare_parameter('min_width_px', 26)
        self.declare_parameter('max_width_ratio', 0.85)
        self.declare_parameter('min_fill_ratio', 0.05)
        # ✎ 2026-10-05: 0.80 → 0.95。小さく正面から見た点灯中の標識はほぼ塗りつぶしの矩形 (0.83) になり、部屋の会場
        # (URP・HDRP の会場) では候補から落ちていた (以前の Built-in の会場は空とつながって低く出ていた)。色の判定を通った候補だけを
        # 使うようにしたので、標識の色でない塗りつぶしの矩形 (壁・板) は通らない
        self.declare_parameter('max_fill_ratio', 0.95)

        # ---- 点灯画素の抽出 (背景に対する相対値) ----
        self.declare_parameter('bright_offset', 28.0)
        # 標識候補に要求する彩度と明度。白いウォールを除くための条件。
        self.declare_parameter('sign_sat_min', 90)
        self.declare_parameter('sign_val_min', 90)
        self.declare_parameter('bright_min_abs', 55.0)

        # ---- 色相判定 ----
        self.declare_parameter('color_sat_min', 70)
        self.declare_parameter('color_val_min', 70)
        self.declare_parameter('color_min_lit', 40)
        self.declare_parameter('color_margin', 0.45)   # 勝ち色が占める最低割合
        self.declare_parameter('shape_agree_bonus', 0.15)

        # ---- 安定化 ----
        self.declare_parameter('vote_window', 7)
        self.declare_parameter('vote_ratio', 0.55)

        # ---- 距離推定 (標識実寸から) ----
        self.declare_parameter('sign_width_m', 0.93)
        self.declare_parameter('focal_px', 530.0)

        self.declare_parameter('debug_view', False)
        self.declare_parameter('process_rate_hz', 15.0)

        p = self.get_parameter
        self.roi_top = float(p('roi_top').value)
        self.roi_bottom = float(p('roi_bottom').value)
        self.sign_bottom_max = float(p('sign_bottom_max').value)
        self.min_aspect = float(p('min_aspect').value)
        self.max_aspect = float(p('max_aspect').value)
        self.min_w = int(p('min_width_px').value)
        self.max_w_ratio = float(p('max_width_ratio').value)
        self.min_fill = float(p('min_fill_ratio').value)
        self.max_fill = float(p('max_fill_ratio').value)
        self.bright_offset = float(p('bright_offset').value)
        self.sign_sat_min = int(p('sign_sat_min').value)
        self.sign_val_min = int(p('sign_val_min').value)
        self.bright_min = float(p('bright_min_abs').value)
        self.sat_min = int(p('color_sat_min').value)
        self.val_min = int(p('color_val_min').value)
        self.min_lit = int(p('color_min_lit').value)
        self.color_margin = float(p('color_margin').value)
        self.shape_bonus = float(p('shape_agree_bonus').value)
        self.vote_ratio = float(p('vote_ratio').value)
        self.sign_w_m = float(p('sign_width_m').value)
        self.focal = float(p('focal_px').value)
        self.debug_view = bool(p('debug_view').value)

        self.votes = deque(maxlen=int(p('vote_window').value))
        self.stable_dir = D_UNKNOWN
        self.stable_count = 0

        self.bridge = CvBridge()
        self.latest = None

        img_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Image, '/camera/image_raw', self.cb_image, img_qos)

        self.pub = self.create_publisher(ArrowSign, '/arrow_sign', 10)
        self.pub_debug = self.create_publisher(Image, '/arrow/debug_image', 1)

        self.create_timer(1.0 / float(p('process_rate_hz').value), self.process)
        self.get_logger().info("ArrowDetector started (color-based).")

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
        # 点の高い候補から順に色を見て、標識の色に判定できた最初のものを使う。
        # ✎ 2026-10-05: 実際の会場らしい部屋 (Unity の URP・HDRP 版) では、明るく彩度の高いコースの赤い壁が細長い塊として
        # 標識より高い点になり、色が判定できずに看板に向かう間の票が毎周 0 になっていた (標識そのものは候補に入っていた)
        cands = self._find_signs(mask, roi.shape[1])
        # 標識の色の画素だけのマスクからも候補を足す。明るい空と地平線・赤い壁の上端が横に長い 1 つの塊になり、そのすぐ上の
        # 標識が飲み込まれて「細長すぎ」で落ちていた (✎ 2026-10-06、Built-in の地面と空だけの会場。部屋でも明るい壁に接すると起きうる)
        cands += self._find_signs(self._luminous_mask(roi, colored_only=True), roi.shape[1])
        cand, judged = (cands[0] if cands else None), None
        for c in cands:
            x, y, bw, bh, sub_mask = c
            if y0 + y + bh > self.sign_bottom_max * h or not sign_surround_dark(roi, x, y, bw, bh):
                continue
            j = classify_arrow_color(roi[y:y + bh, x:x + bw], sub_mask,
                                     sat_min=self.sat_min, val_min=self.val_min,
                                     min_lit=self.min_lit, margin=self.color_margin)
            if j[0] != D_UNKNOWN:
                cand, judged = c, j
                break

        out = ArrowSign()
        out.header = msg.header

        direction = D_UNKNOWN
        if cand is None:
            out.detected = False
            out.direction = D_UNKNOWN
            out.confidence = 0.0
        else:
            x, y, bw, bh, sub_mask = cand
            if judged is not None:
                direction, conf, _ = judged
            else:
                direction, conf = D_UNKNOWN, 0.0

            # 形状で裏取り (左右のみ)。一致で加点、矛盾で減点。
            if direction in (D_LEFT, D_RIGHT):
                shape_dir, _ = arrow_shape_side(sub_mask)
                if shape_dir == direction:
                    conf = min(1.0, conf + self.shape_bonus)
                elif shape_dir != D_UNKNOWN:
                    conf = max(0.0, conf - self.shape_bonus)

            out.detected = True
            out.direction = int(direction)
            out.confidence = float(conf)
            out.distance_m = float(self.sign_w_m * self.focal / max(1.0, bw))
            cx = x + bw / 2.0
            out.bearing_rad = float(np.arctan2((w / 2.0 - cx), self.focal))

        self.votes.append(direction)
        self._update_stable()
        out.stable_direction = int(self.stable_dir)
        out.stable_count = int(self.stable_count)
        self.pub.publish(out)

        if self.debug_view:
            self._publish_debug(frame, mask, cand, y0, out)

    # =================================================================
    def _luminous_mask(self, roi, colored_only=False):
        """
        標識候補の画素を抽出する。

        「明るい画素」だけで探すと、コースの **白いウォール** を拾ってしまう
        (実際に取り違えた)。標識は色相で方向を符号化した LED なので、
        候補は「発光していて、かつ指定の色相帯にある彩度の高い画素」に絞る。
        白 (彩度が低い) はここで落ちる。
        色相帯から外れた発光体だけは、形で拾えるよう弱い明るさ条件も残す
        (実機の照明ムラで彩度が落ちた場合の保険)。
        """
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        Hh = hsv[:, :, 0]
        S = hsv[:, :, 1]
        V = hsv[:, :, 2]
        bg = float(np.median(V))
        th = max(self.bright_min, bg + self.bright_offset)

        in_band = np.zeros(Hh.shape, bool)
        for lo, hi in DEFAULT_HUE_BANDS.values():
            in_band |= (Hh >= lo) & (Hh <= hi)
        colored = in_band & (S >= self.sign_sat_min) & (V >= self.sign_val_min)
        bright_only = (V > th) & (S >= self.sign_sat_min * 0.6)
        mask = (colored if colored_only else (colored | bright_only)).astype(np.uint8) * 255

        k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        kx = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kx)
        return mask

    def _find_sign(self, mask, img_w):
        """細長い横長の連結成分を標識候補として選ぶ (いちばん点の高いもの)。"""
        c = self._find_signs(mask, img_w)
        return c[0] if c else None

    def _find_signs(self, mask, img_w, limit=4):
        """細長い横長の連結成分を、標識らしさの点の高い順に最大 limit 個返す。"""
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        found = []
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
            aspect_score = np.exp(-abs(aspect - 4.9) / 3.0)
            size_score = min(1.0, bw / (img_w * 0.35))
            score = aspect_score * (0.5 + 0.5 * size_score)
            found.append((score, i, x, y, bw, bh))
        found.sort(key=lambda f: -f[0])
        return [(x, y, bw, bh, (labels[y:y + bh, x:x + bw] == i).astype(np.uint8) * 255)
                for _, i, x, y, bw, bh in found[:limit]]

    # =================================================================
    def _update_stable(self):
        """直近ウィンドウの多数決。誤検出 1 フレームで進路を変えないため。"""
        if len(self.votes) < self.votes.maxlen:
            return
        for d in (D_LEFT, D_RIGHT, D_CENTER):
            cnt = sum(1 for v in self.votes if v == d)
            if cnt >= self.vote_ratio * len(self.votes):
                if self.stable_dir != d:
                    self.get_logger().info(
                        f"矢印確定: {_DIR_NAME[d]} ({cnt}/{len(self.votes)})")
                    self.stable_count = 0
                self.stable_dir = d
                self.stable_count += 1
                return
        self.stable_dir = D_UNKNOWN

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
        cv2.putText(dbg,
                    f"arrow={_DIR_NAME.get(out.stable_direction, '?')} "
                    f"conf={out.confidence:.2f}",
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
