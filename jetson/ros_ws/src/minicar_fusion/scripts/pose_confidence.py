#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
「自己位置が怪しいか」の判定 (ROS 非依存)。

照合の点数 (適合度) では、直線で前後にずれても左右の壁に合うので気づけない。11/8 予選 8 走行の記録では、
40 cm を超えるずれのうち、点数 0.55 未満で見つかったのは 7 % だけだった。そこで「最後に確かめてから、
どれだけ進んだか」で決める。

  確かめた: 照合で前後まで決まり (along_gain)、直しが confirm_corr_m 未満
  怪しい  : 確かめてから進んだ距離 × 速さの誤差 > err_limit_m
            または、前後が決まる照合の直しが big_corr_m 以上 (次に確かめるまで)
            または、一度も確かめていない・再位置決めで飛んだ直後
"""


class PoseConfidence:

    def __init__(self, speed_err=0.14, err_limit_m=0.15, confirm_corr_m=0.10,
                 big_corr_m=0.20, min_fit=0.55, min_gain=0.0005):
        self.reach = float(err_limit_m) / max(1e-3, float(speed_err))   # 確かめてから、ここまでは信じる [m]
        self.confirm_corr = float(confirm_corr_m)
        self.big_corr = float(big_corr_m)
        self.min_fit = float(min_fit)
        self.min_gain = float(min_gain)
        self._at = None                 # 最後に確かめたときの走行距離

    def lose(self):
        """確かめた記録を捨てる (置き直した・再位置決めで飛んだ)。"""
        self._at = None

    def on_match(self, fit, along_gain, corr_m, distance):
        """照合 1 回の結果。corr_m は直しの大きさ (横だけに絞る前)。"""
        if fit < self.min_fit or along_gain < self.min_gain:
            return                      # 前後は決まっていない = 何も確かめていない
        if corr_m >= self.big_corr:
            self.lose()
        elif corr_m < self.confirm_corr:
            self._at = float(distance)

    def sure(self, distance):
        return self._at is not None and abs(float(distance) - self._at) <= self.reach
