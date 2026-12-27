#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""arrow_detector の色相判定を合成矢印画像で単体テスト (ROS要source)。"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src', 'minicar_perception', 'scripts'))
import numpy as np
import cv2
from arrow_detector import (classify_arrow_color, arrow_shape_side, sign_surround_dark,
                            D_LEFT, D_RIGHT, D_CENTER, D_UNKNOWN, _DIR_NAME)

# BGR。規約 p.30 の写真の色 (sim・Unity と同じ色相)。明るさの段階を下の色とそろえるため、最大値を 255 にしてある
BLUE = (255, 135, 43)
PURPLE = (255, 43, 113)
LED_GREEN = (117, 255, 109)
# 以前の資料 (parking-signal) の色。これも読めること
CYAN = (255, 255, 0)
MAGENTA = (255, 0, 255)
YELLOW = (0, 255, 255)
RED = (0, 0, 255)
ORANGE = (0, 110, 255)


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
        ('left', BLUE, D_LEFT),
        ('right', PURPLE, D_RIGHT),
        ('center', LED_GREEN, D_CENTER),
        ('left', CYAN, D_LEFT),
        ('right', MAGENTA, D_RIGHT),
        ('center', YELLOW, D_CENTER),
    ]
    neg = [('left', RED), ('right', ORANGE)]  # 非仕様色 → 方向確定しない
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

    print("=== 非仕様色 (赤/橙) は方向確定しないこと ===")
    negok = 0
    for kind, color in neg:
        img = make_arrow(kind, color, brightness=0.8)
        d, conf, counts = classify_arrow_color(img, None)
        rejected = d not in (D_LEFT, D_RIGHT, D_CENTER)
        negok += rejected
        print(f"  {color} -> {_DIR_NAME[d]} conf={conf:.2f} ({'OK reject' if rejected else 'FALSE POSITIVE'})")

    print("=== まわりが黒い板か (芝・マットとの区別) ===")
    sur = 0
    for bg, want in ((15, True), (180, False), (220, False)):      # 点灯部の明るさとの比 (0.62) で見る
        big = np.full((60, 160, 3), bg, np.uint8)
        big[22:38, 32:128] = make_arrow('center', LED_GREEN, bg=bg)
        good = sign_surround_dark(big, 50, 22, 60, 16) == want
        sur += good
        print(f"  まわりの明るさ {bg}: {'OK' if good else 'NG'}")
    grass = np.full((60, 160, 3), (60, 200, 140), np.uint8)
    good = not sign_surround_dark(grass, 50, 22, 60, 16)
    sur += good
    print(f"  一面の芝: {'OK' if good else 'NG'}")

    print(f"\n総合: 仕様色 {ok}/{total}, 非仕様色除外 {negok}/{len(neg)}, 黒い板 {sur}/4")
    return ok == total and negok == len(neg) and sur == 4


if __name__ == '__main__':
    sys.exit(0 if run() else 1)
