#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合成カメラの壁/床描画をオフライン確認する。コース上の数点から1枚ずつ描く。"""
import sys
import math

sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')

import numpy as np
import cv2
import rclpy

from vehicle_sim import VehicleSim

rclpy.init()
node = VehicleSim()
node.cv2 = cv2
node.use_camera = True
node._build_wall_tiles()


def render(x, y, yaw):
    node.x, node.y, node.yaw = x, y, yaw
    W, H = node.cam_w, node.cam_h
    img = np.empty((H, W, 3), np.uint8)
    hor = int(np.clip(node._horizon_row(), 0, H))
    img[:hor] = (110, 110, 110)
    img[hor:] = (95, 95, 92)
    node._draw_floor_speckle(img)
    node._draw_walls(img)
    node._draw_arrow_board(img)
    return img


# コース中心線上の代表点 (進行方向を向く)
course = node.course
idxs = [0, 12, 22, 30, 36, 42]
tiles = []
for k in idxs:
    k = min(k, len(course.center) - 2)
    x, y = course.center[k]
    nx, ny = course.center[k + 1]
    yaw = math.atan2(ny - y, nx - x)
    img = render(x, y, yaw)
    cv2.putText(img, f'wp{k} ({x:.1f},{y:.1f})', (4, 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.imwrite(f'/home/jetson/ros_ws/scratchpad/wall_wp{k}.png', img)
    tiles.append(img)
    # 壁までの距離の目安を出す
    print(f'wp{k}: pos=({x:.2f},{y:.2f}) yaw={math.degrees(yaw):6.1f}deg '
          f'赤白画素={int(np.sum((img[:, :, 2] > 140) & (img[:, :, 0] < 90)))}/'
          f'{int(np.sum(np.all(img > 200, axis=2)))}')

rows = [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]
cv2.imwrite('/home/jetson/ros_ws/scratchpad/wall_sheet.png', np.vstack(rows))
print('saved wall_sheet.png')
rclpy.shutdown()
