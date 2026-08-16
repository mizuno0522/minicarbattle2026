#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BEV (鳥瞰変換) ユーティリティ。lane_detector / parking_detector が共用する。

BEV 画像座標系:
    u : 右方向 [px]
    v : 下方向 [px]
    車両は画像下端中央付近 (cx, y_near) にいて、前方が画像上方向。

base_link 座標系:
    x : 前方 [m]
    y : 左方 [m]
"""

import os

import numpy as np
import cv2
import yaml


class BevTransform:
    """ホモグラフィによる BEV 変換と、BEV画素 ↔ base_link 座標の相互変換。"""

    def __init__(self, homography, src_size, bev_size, px_per_m,
                 near_offset_px, near_x_m):
        self.H = np.asarray(homography, dtype=np.float64).reshape(3, 3)
        self.src_w, self.src_h = src_size
        self.bev_w, self.bev_h = bev_size
        self.ppm = float(px_per_m)
        self.near_offset_px = int(near_offset_px)
        self.near_x_m = float(near_x_m)

        self.cx = self.bev_w / 2.0
        self.y_near = self.bev_h - self.near_offset_px
        self._warned_aspect = False

    # -----------------------------------------------------------------
    @classmethod
    def from_yaml(cls, path, near_x_m=0.15):
        with open(path, 'r') as f:
            d = yaml.safe_load(f)
        return cls(
            homography=d['homography'],
            src_size=(d['source_width'], d['source_height']),
            bev_size=(d['bev_width'], d['bev_height']),
            px_per_m=d['px_per_m'],
            near_offset_px=d.get('near_offset_px', 20),
            near_x_m=d.get('near_x_m', near_x_m),
        )

    @classmethod
    def identity_fallback(cls, src_w=640, src_h=360, bev_w=320, bev_h=320,
                          px_per_m=160.0, near_x_m=0.15):
        """
        キャリブレーション未実施でも動くための暫定ホモグラフィ。

        画像下半分の台形を BEV 矩形に写す固定値。
        寸法は当てにならないので、必ず calibrate_fisheye.py bev で作り直すこと。
        """
        src = np.float32([
            [src_w * 0.08, src_h * 0.98],   # 左手前
            [src_w * 0.92, src_h * 0.98],   # 右手前
            [src_w * 0.62, src_h * 0.58],   # 右奥
            [src_w * 0.38, src_h * 0.58],   # 左奥
        ])
        cx = bev_w / 2.0
        y_near = bev_h - 20
        half = 0.30 * px_per_m       # 想定 0.6m 幅
        depth = 0.80 * px_per_m      # 想定 0.8m 先
        dst = np.float32([
            [cx - half, y_near],
            [cx + half, y_near],
            [cx + half, y_near - depth],
            [cx - half, y_near - depth],
        ])
        H = cv2.getPerspectiveTransform(src, dst)
        return cls(H, (src_w, src_h), (bev_w, bev_h), px_per_m, 20, near_x_m)

    # -----------------------------------------------------------------
    def warp(self, img):
        if img.shape[1] != self.src_w or img.shape[0] != self.src_h:
            # 単なる解像度違いなら拡縮で吸収できるが、**縦横比が違う**なら
            # 画像の切り出し方が較正時と食い違っている (camera_node の
            # crop_top_frac を変えて BEV を作り直していない等)。黙って
            # 引き伸ばすと距離が静かにずれるので必ず知らせる。
            if not self._warned_aspect:
                a_img = img.shape[1] / float(img.shape[0])
                a_src = self.src_w / float(self.src_h)
                if abs(a_img - a_src) / a_src > 0.02:
                    print(f"[BevTransform] 警告: 入力 {img.shape[1]}x"
                          f"{img.shape[0]} と較正時 {self.src_w}x{self.src_h} "
                          f"で縦横比が違う。BEV の距離が狂う。"
                          f"クロップ設定を確認し BEV を作り直すこと")
                self._warned_aspect = True
            img = cv2.resize(img, (self.src_w, self.src_h))
        return cv2.warpPerspective(img, self.H, (self.bev_w, self.bev_h),
                                   flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT,
                                   borderValue=0)

    # -----------------------------------------------------------------
    def px_to_base(self, u, v):
        """BEV 画素 → base_link 座標 [m]"""
        x = (self.y_near - v) / self.ppm + self.near_x_m
        y = (self.cx - u) / self.ppm
        return x, y

    def base_to_px(self, x, y):
        """base_link 座標 [m] → BEV 画素"""
        v = self.y_near - (x - self.near_x_m) * self.ppm
        u = self.cx - y * self.ppm
        return u, v

    def row_to_x(self, v):
        return (self.y_near - v) / self.ppm + self.near_x_m

    def x_to_row(self, x):
        return int(round(self.y_near - (x - self.near_x_m) * self.ppm))


def load_bev(pkg_share, filename='bev_homography.yaml', near_x_m=0.15,
             logger=None):
    """設定ファイルがあれば読み、無ければフォールバックを返す。"""
    path = os.path.join(pkg_share, 'config', filename)
    try:
        bev = BevTransform.from_yaml(path, near_x_m=near_x_m)
        if logger:
            logger.info(f"BEV ホモグラフィ読込: {path}")
        return bev
    except Exception as e:  # noqa: BLE001
        if logger:
            logger.warn(
                f"BEV 設定を読めません ({e})。暫定値で動作します。"
                f" calibrate_fisheye.py bev で作成してください。"
            )
        return BevTransform.identity_fallback(near_x_m=near_x_m)
