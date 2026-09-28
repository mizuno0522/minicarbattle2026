#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
コントローラ名の定義。

BehaviorTree が /active_controller に publish する文字列と、
minicar_control の各コントローラが自分の名前として持つ文字列は
必ず一致させる必要がある。取り違えると「どのコントローラも動かず
車が止まったまま = 救済扱い」になるため、ここに一元化する。
"""

CTRL_NONE = ''
CTRL_LANE_FOLLOW = 'lane_follow'
CTRL_WALL_FOLLOW = 'wall_follow'
CTRL_RECOVERY = 'recovery'
CTRL_PARKING = 'parking'
CTRL_OVERTAKE = 'overtake'
CTRL_PATH_FOLLOW = 'path_follow'
CTRL_MPPI = 'mppi'
CTRL_TELEOP = 'teleop'
CTRL_TURNAROUND = 'turnaround'     # 逆向きにされたときの切り返し

ALL_CONTROLLERS = (
    CTRL_LANE_FOLLOW,
    CTRL_WALL_FOLLOW,
    CTRL_RECOVERY,
    CTRL_PARKING,
    CTRL_OVERTAKE,
    CTRL_PATH_FOLLOW,
    CTRL_MPPI,
    CTRL_TELEOP,
    CTRL_TURNAROUND,
)
