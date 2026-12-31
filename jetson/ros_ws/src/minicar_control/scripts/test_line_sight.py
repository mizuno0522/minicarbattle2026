#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""line_sight.py の単体テスト (ROS なしで動く): python3 test_line_sight.py"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from line_sight import line_sight, shift_points

FAILS = []


def check(cond, label, detail=''):
    print(('  OK  ' if cond else '  NG  ') + label + (f'  {detail}' if detail else ''))
    if not cond:
        FAILS.append(label)


def wall(x0, y0, x1, y1, step=0.03):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
    return np.c_[np.linspace(x0, x1, n), np.linspace(y0, y1, n)]


straight = np.c_[np.arange(0, 4.21, 0.15), np.zeros(29)]
t = np.arange(0, math.pi / 2, 0.15 / 0.8)
turn = np.r_[np.c_[np.arange(0, 1.0, 0.15), np.zeros(7)],
             np.c_[0.95 + 0.8 * np.sin(t), 0.8 - 0.8 * np.cos(t)],
             np.c_[np.full(16, 1.75), np.arange(0.85, 3.2, 0.15)]]       # 1 m 先から左へ直角に曲がる
front = wall(2.2, -1.0, 2.2, 3.0)                                       # 曲がれば当たらない正面の壁

d = line_sight(turn, front)
check(d > 3.5, '線が曲がって避ける正面の壁では縮まない', f'{d:.2f} m')
d = line_sight(straight, front)
check(abs(d - 2.05) < 0.08, 'まっすぐな線なら、正面の壁の 15 cm 手前まで', f'{d:.2f} m')
d = line_sight(turn, wall(1.4, 1.5, 2.2, 1.5))
check(2.6 < d < 2.95, '曲がった先の、線の上の物で止まる', f'{d:.2f} m')
d = line_sight(straight, np.array([[1.5, 0.0]]))
check(d > 4.0, '1 点だけなら数えない', f'{d:.2f} m')
d = line_sight(straight, wall(-0.5, 0.13, 0.2, 0.13))
check(d > 4.0, '車のすぐ横の壁では止まらない', f'{d:.2f} m')
d = line_sight(straight + [0.0, 0.4], wall(3.0, 0.3, 3.0, 0.5))
check(abs(d - 2.87) < 0.12, '線から 40 cm 外れていても、線へ寄る道で見る', f'{d:.2f} m')
p = shift_points(np.array([[2.0, 0.0]]), 3.0, 0.0, 0.1)
check(np.allclose(p, [[1.7, 0.0]]), '3 m/s で 0.1 秒後の点は 0.3 m 近い')
p = shift_points(shift_points(np.array([[2.0, 0.5]]), 3.0, 1.5, 0.1), 3.0, 1.5, -0.1)
check(np.allclose(p, [[2.0, 0.5]], atol=2e-3), '戻すと元の点になる')
print()
if FAILS:
    print(f'=== {len(FAILS)} 件失敗: {FAILS} ===')
    sys.exit(1)
print('=== 全テスト成功 ===')
