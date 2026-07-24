#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
手動操作 (調整用)。

★ 本番走行では起動しないこと。レギュレーション上、
   スタート以外の遠隔操作は失格になる。
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('minicar_teleop')
    params = os.path.join(pkg, 'config', 'teleop.yaml')

    return LaunchDescription([
        Node(package='minicar_teleop', executable='joystick_teleop.py',
             name='joystick_teleop', output='screen', parameters=[params]),
    ])
