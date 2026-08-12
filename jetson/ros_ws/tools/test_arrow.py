#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""arrow_detector の色相判定を合成矢印画像で単体テスト (ROS要source)。"""
import sys
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_perception/scripts')
import numpy as np
import cv2
from arrow_detector import (classify_arrow_color, arrow_shape_side,
                            D_LEFT, D_RIGHT, D_CENTER, D_UNKNOWN, _DIR_NAME)

# BGR
CYAN = (255, 255, 0)
MAGENTA = (255, 0, 255)
YELLOW = (0, 255, 255)
RED = (0, 0, 255)
GREEN = (0, 255, 0)


def make_arrow(kind, color, w=96, h=16, brightness=1.0, blur=0, bg=15):
    img = np.full((h, w, 3), bg, np.uint8)
    col = tuple(int(round(c * brightness)) for c in color)
    if kind == 'left':
        cv2.fillPoly(img, [np.array([[8, 8], [28, 1], [28, 15]])], col)
        cv2.rectangle(img, (26, 5), (w - 4, 11), col, -1)
    elif kind == 'right':
        cv2.fillPoly(img, [np.array([[w - 8, 8], [w - 28, 1], [w - 28, 15]])], col)
        cv2.rectangle(img, (4, 5), (w - 26, 11), col, -1)
    elif kind == 'center':  # up-pointing triangle
        cv2.fillPoly(img, [np.array([[w // 2, 1], [18, 15], [w - 18, 15]])], col)
    if blur:
        img = cv2.GaussianBlur(img, (blur | 1, blur | 1), 0)
    return img


def run():
    cases = [
        # (kind, color, expected_dir)
        ('left', CYAN, D_LEFT),
        ('right', MAGENTA, D_RIGHT),
        ('center', YELLOW, D_CENTER),
    ]
    neg = [('left', RED), ('right', GREEN)]  # 非仕様色 → 方向確定しない
    ok = 0
    total = 0
    print("=== 仕様色 (濃淡・ブラー変化) ===")
    for kind, color, exp in cases:
        for bright in (1.0, 0.6, 0.4, 0.28):
            for blur in (0, 3, 5):
                img = make_arrow(kind, color, brightness=bright, blur=blur)
                d, conf, counts = classify_arrow_color(img, None)
                total += 1
                good = (d == exp)
                ok += good
                if not good:
                    print(f"  NG {kind:6s} b={bright:.2f} blur={blur} "
                          f"-> {_DIR_NAME[d]} conf={conf:.2f} {counts}")
        # 代表1件の詳細
        img = make_arrow(kind, color, brightness=0.5, blur=3)
        d, conf, counts = classify_arrow_color(img, None)
        sd, _ = arrow_shape_side((cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[:, :, 2] > 40).astype(np.uint8) * 255)
        print(f"  {kind:6s}: color->{_DIR_NAME[d]} conf={conf:.2f} shape->{_DIR_NAME[sd]}")

    print(f"仕様色 判定: {ok}/{total} 正解")

    print("=== 非仕様色 (赤/緑) は方向確定しないこと ===")
    negok = 0
    for kind, color in neg:
        img = make_arrow(kind, color, brightness=0.8)
        d, conf, counts = classify_arrow_color(img, None)
        rejected = d not in (D_LEFT, D_RIGHT, D_CENTER)
        negok += rejected
        print(f"  {color} -> {_DIR_NAME[d]} conf={conf:.2f} ({'OK reject' if rejected else 'FALSE POSITIVE'})")

    print(f"\n総合: 仕様色 {ok}/{total}, 非仕様色除外 {negok}/{len(neg)}")
    return ok == total and negok == len(neg)


if __name__ == '__main__':
    sys.exit(0 if run() else 1)
