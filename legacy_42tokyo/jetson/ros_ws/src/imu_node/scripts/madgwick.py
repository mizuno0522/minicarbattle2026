#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import numpy as np

class MadgwickAHRS:
    def __init__(self, sample_period=1/256.0, beta=0.1):
        self.sample_period = sample_period
        self.beta = beta
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # 初期クォータニオン

    def update_imu(self, gx, gy, gz, ax, ay, az):
        q1, q2, q3, q4 = self.q
        norm = math.sqrt(ax*ax + ay*ay + az*az)
        if norm == 0:
            return self.q
        ax /= norm
        ay /= norm
        az /= norm

        # ジャイロをラジアンに変換
        gx = math.radians(gx)
        gy = math.radians(gy)
        gz = math.radians(gz)

        # Gradient descent algorithm corrective step（省略可）

        # クォータニオン微分
        qDot1 = 0.5 * (-q2*gx - q3*gy - q4*gz)
        qDot2 = 0.5 * (q1*gx + q3*gz - q4*gy)
        qDot3 = 0.5 * (q1*gy - q2*gz + q4*gx)
        qDot4 = 0.5 * (q1*gz + q2*gy - q3*gx)

        # 更新
        q1 += qDot1 * self.sample_period
        q2 += qDot2 * self.sample_period
        q3 += qDot3 * self.sample_period
        q4 += qDot4 * self.sample_period

        # 正規化
        norm = math.sqrt(q1*q1 + q2*q2 + q3*q3 + q4*q4)
        self.q = np.array([q1/norm, q2/norm, q3/norm, q4/norm])
        return self.q
