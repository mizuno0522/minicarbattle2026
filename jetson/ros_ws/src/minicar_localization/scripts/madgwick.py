#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Madgwick AHRS フィルタ (6軸 IMU 版 / 9軸 MARG 版)。

旧実装 (legacy_42tokyo/.../imu_node/scripts/madgwick.py) には
以下の不具合があったため書き直している:

  1. 入力が既に rad/s なのに math.radians() で再変換していた
     → ヨーレートが 1/57.3 に縮小され、姿勢がほとんど動かなかった。
  2. 勾配降下法による補正ステップが実装されておらず、
     純粋なジャイロ積分になっていた (加速度によるロール/ピッチ補正なし)。

参考: S.O.H. Madgwick, "An efficient orientation filter for inertial and
inertial/magnetic sensor arrays", 2010.

クォータニオンは [w, x, y, z] の順で保持する。
"""

import math

import numpy as np


class MadgwickAHRS:
    """6軸(ジャイロ+加速度)または9軸(+地磁気)の姿勢推定。"""

    def __init__(self, sample_period=1.0 / 100.0, beta=0.05):
        """
        sample_period : サンプリング周期 [s]
        beta          : フィルタゲイン。大きいほど加速度を信用し収束が速いが
                        振動に弱くなる。でこぼこ道(⑦)を考えると 0.03-0.08 が目安。
        """
        self.sample_period = float(sample_period)
        self.beta = float(beta)
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

    # -----------------------------------------------------------------
    def reset(self, q=None):
        self.q = np.array([1.0, 0.0, 0.0, 0.0]) if q is None else np.array(q, dtype=np.float64)

    # -----------------------------------------------------------------
    def update_imu(self, gx, gy, gz, ax, ay, az, dt=None):
        """
        6軸更新。ジャイロは rad/s、加速度は任意単位 (正規化されるため m/s^2 でよい)。
        dt を渡すと sample_period の代わりに使う (可変周期対応)。
        """
        if dt is None:
            dt = self.sample_period

        q1, q2, q3, q4 = self.q

        # --- ジャイロによるクォータニオン微分 ---
        qDot1 = 0.5 * (-q2 * gx - q3 * gy - q4 * gz)
        qDot2 = 0.5 * (q1 * gx + q3 * gz - q4 * gy)
        qDot3 = 0.5 * (q1 * gy - q2 * gz + q4 * gx)
        qDot4 = 0.5 * (q1 * gz + q2 * gy - q3 * gx)

        norm_a = math.sqrt(ax * ax + ay * ay + az * az)
        if norm_a > 1e-9:
            ax /= norm_a
            ay /= norm_a
            az /= norm_a

            # --- 目的関数 f と ヤコビアン J による勾配 ---
            _2q1, _2q2, _2q3, _2q4 = 2.0 * q1, 2.0 * q2, 2.0 * q3, 2.0 * q4
            _4q1, _4q2, _4q3 = 4.0 * q1, 4.0 * q2, 4.0 * q3
            _8q2, _8q3 = 8.0 * q2, 8.0 * q3
            q1q1, q2q2 = q1 * q1, q2 * q2
            q3q3, q4q4 = q3 * q3, q4 * q4

            s1 = _4q1 * q3q3 + _2q3 * ax + _4q1 * q2q2 - _2q2 * ay
            s2 = (_4q2 * q4q4 - _2q4 * ax + 4.0 * q1q1 * q2 - _2q1 * ay
                  - _4q2 + _8q2 * q2q2 + _8q2 * q3q3 + _4q2 * az)
            s3 = (4.0 * q1q1 * q3 + _2q1 * ax + _4q3 * q4q4 - _2q4 * ay
                  - _4q3 + _8q3 * q2q2 + _8q3 * q3q3 + _4q3 * az)
            s4 = 4.0 * q2q2 * q4 - _2q2 * ax + 4.0 * q3q3 * q4 - _2q3 * ay

            norm_s = math.sqrt(s1 * s1 + s2 * s2 + s3 * s3 + s4 * s4)
            if norm_s > 1e-9:
                s1 /= norm_s
                s2 /= norm_s
                s3 /= norm_s
                s4 /= norm_s

                qDot1 -= self.beta * s1
                qDot2 -= self.beta * s2
                qDot3 -= self.beta * s3
                qDot4 -= self.beta * s4

        q1 += qDot1 * dt
        q2 += qDot2 * dt
        q3 += qDot3 * dt
        q4 += qDot4 * dt

        norm_q = math.sqrt(q1 * q1 + q2 * q2 + q3 * q3 + q4 * q4)
        if norm_q < 1e-9:
            return self.q
        self.q = np.array([q1 / norm_q, q2 / norm_q, q3 / norm_q, q4 / norm_q])
        return self.q

    # -----------------------------------------------------------------
    def update_marg(self, gx, gy, gz, ax, ay, az, mx, my, mz, dt=None):
        """
        9軸更新。屋内で鉄骨や SUS 支柱・ステージライトの影響を受けるため、
        本大会では既定で使わない (imu_filter_node の use_magnetometer 参照)。
        """
        if dt is None:
            dt = self.sample_period

        norm_m = math.sqrt(mx * mx + my * my + mz * mz)
        if norm_m < 1e-9:
            return self.update_imu(gx, gy, gz, ax, ay, az, dt)
        mx /= norm_m
        my /= norm_m
        mz /= norm_m

        q1, q2, q3, q4 = self.q

        qDot1 = 0.5 * (-q2 * gx - q3 * gy - q4 * gz)
        qDot2 = 0.5 * (q1 * gx + q3 * gz - q4 * gy)
        qDot3 = 0.5 * (q1 * gy - q2 * gz + q4 * gx)
        qDot4 = 0.5 * (q1 * gz + q2 * gy - q3 * gx)

        norm_a = math.sqrt(ax * ax + ay * ay + az * az)
        if norm_a > 1e-9:
            ax /= norm_a
            ay /= norm_a
            az /= norm_a

            # 地磁気を地球座標系へ回して水平成分を求める
            hx = (2.0 * mx * (0.5 - q3 * q3 - q4 * q4)
                  + 2.0 * my * (q2 * q3 - q1 * q4)
                  + 2.0 * mz * (q2 * q4 + q1 * q3))
            hy = (2.0 * mx * (q2 * q3 + q1 * q4)
                  + 2.0 * my * (0.5 - q2 * q2 - q4 * q4)
                  + 2.0 * mz * (q3 * q4 - q1 * q2))
            bx = math.sqrt(hx * hx + hy * hy)
            bz = (2.0 * mx * (q2 * q4 - q1 * q3)
                  + 2.0 * my * (q3 * q4 + q1 * q2)
                  + 2.0 * mz * (0.5 - q2 * q2 - q3 * q3))

            # 推定重力方向と推定磁場方向
            vx = 2.0 * (q2 * q4 - q1 * q3)
            vy = 2.0 * (q1 * q2 + q3 * q4)
            vz = q1 * q1 - q2 * q2 - q3 * q3 + q4 * q4

            wx = 2.0 * bx * (0.5 - q3 * q3 - q4 * q4) + 2.0 * bz * (q2 * q4 - q1 * q3)
            wy = 2.0 * bx * (q2 * q3 - q1 * q4) + 2.0 * bz * (q1 * q2 + q3 * q4)
            wz = 2.0 * bx * (q1 * q3 + q2 * q4) + 2.0 * bz * (0.5 - q2 * q2 - q3 * q3)

            # 誤差 = 測定値と推定値の外積
            ex = (ay * vz - az * vy) + (my * wz - mz * wy)
            ey = (az * vx - ax * vz) + (mz * wx - mx * wz)
            ez = (ax * vy - ay * vx) + (mx * wy - my * wx)

            qDot2 += self.beta * ex
            qDot3 += self.beta * ey
            qDot4 += self.beta * ez

        q1 += qDot1 * dt
        q2 += qDot2 * dt
        q3 += qDot3 * dt
        q4 += qDot4 * dt

        norm_q = math.sqrt(q1 * q1 + q2 * q2 + q3 * q3 + q4 * q4)
        if norm_q < 1e-9:
            return self.q
        self.q = np.array([q1 / norm_q, q2 / norm_q, q3 / norm_q, q4 / norm_q])
        return self.q

    # -----------------------------------------------------------------
    def euler(self):
        """(roll, pitch, yaw) [rad] を返す。"""
        w, x, y, z = self.q
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        sinp = 2.0 * (w * y - z * x)
        sinp = max(-1.0, min(1.0, sinp))
        pitch = math.asin(sinp)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return roll, pitch, yaw
