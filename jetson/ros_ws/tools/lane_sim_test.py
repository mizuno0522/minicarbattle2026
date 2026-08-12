#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
合成カメラ画像を本物の lane_detector に通し、コースの真値と突き合わせる。

真値: course.nearest() の横偏差 d (+左)。LaneInfo.cross_track_error_m は
「コリドー中心が車から見てどちら側か」(+左) なので、真値は -d になる。
"""
import sys
import math

sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_perception/scripts')

import numpy as np
import cv2
import rclpy
from cv_bridge import CvBridge

from vehicle_sim import VehicleSim
from lane_detector import LaneDetector
from bev import BevTransform

BEV_YAML = '/home/jetson/ros_ws/src/minicar_perception/config/bev_sim.yaml'

rclpy.init()
sim = VehicleSim()
sim.cv2 = cv2
sim.use_camera = True
sim._build_wall_tiles()

det = LaneDetector()
det.bev = BevTransform.from_yaml(BEV_YAML)
bridge = CvBridge()

captured = {}
det.pub_lane.publish = lambda m: captured.__setitem__('lane', m)
det.pub_speed.publish = lambda m: None


def render(x, y, yaw):
    sim.x, sim.y, sim.yaw = x, y, yaw
    W, H = sim.cam_w, sim.cam_h
    img = np.empty((H, W, 3), np.uint8)
    hor = int(np.clip(sim._horizon_row(), 0, H))
    img[:hor] = (110, 110, 110)
    img[hor:] = (95, 95, 92)
    sim._draw_floor_speckle(img)
    sim._draw_walls(img)
    return img


def truth_cte(x, y, yaw, la=0.55):
    """
    真値の横偏差 = 先行注視点で左右の壁までの距離の差の半分 (+左)。

    lane_detector が返すのは「物理的なコリドー (壁と壁の間) の中心」なので、
    真値も course.center の走行ラインではなく壁から取る。
    """
    from course import raycast
    px = x + la * math.cos(yaw)
    py = y + la * math.sin(yaw)
    dl = raycast(sim.segs, px, py, yaw + math.pi / 2, 5.0)
    dr = raycast(sim.segs, px, py, yaw - math.pi / 2, 5.0)
    return (dl - dr) / 2.0, dl + dr


def run(x, y, yaw, label):
    img = render(x, y, yaw)
    msg = bridge.cv2_to_imgmsg(img, 'bgr8')
    msg.header.frame_id = 'camera'
    det.latest_image = msg
    captured.clear()
    # 床色モデルを落ち着かせるため数フレーム流す
    for _ in range(6):
        det.latest_image = msg
        det.process()
    lane = captured.get('lane')
    truth, truth_w = truth_cte(x, y, yaw)
    if lane is None or not lane.valid:
        print(f'{label:26s} 真値cte={truth:+.3f}  → valid=False '
              f'(conf={0.0 if lane is None else lane.confidence:.2f})')
        return None
    err = lane.cross_track_error_m - truth
    print(f'{label:26s} 真値cte={truth:+.3f} 検出cte={lane.cross_track_error_m:+.3f} '
          f'誤差={err:+.3f}m 幅={lane.corridor_width_m:.2f}/{truth_w:.2f}m '
          f'見通し={lane.free_distance_m:.2f}m conf={lane.confidence:.2f} '
          f'he={lane.heading_error_rad:+.2f}')
    return err


course = sim.course
# --- 直線 (L1 下段レーン x=6.6 は上下とも壁がある区間) で横位置を振る ---
errs = []
for off in (-0.15, -0.07, 0.0, +0.07, +0.15):
    e = run(6.6, 1.21 + off, 0.0, f'直線 off={off:+.2f}m')
    if e is not None:
        errs.append(e)

# --- 直線でヨー角を振る ---
for yaw_deg in (-8.0, +8.0):
    run(6.6, 1.21, math.radians(yaw_deg), f'直線 yaw={yaw_deg:+.0f}deg')

# --- 狭い道 (⑤ x 3.11-5.03, 仕切り y=5.557 の上側) ---
run(4.20, 5.95, math.pi, '狭い道 中央')
run(4.20, 5.85, math.pi, '狭い道 やや仕切り寄り')

# --- カーブ (右下の八角コーナー入口付近) ---
k = 24
x0, y0 = course.center[k]
x1, y1 = course.center[k + 1]
run(x0, y0, math.atan2(y1 - y0, x1 - x0), 'カーブ手前')

if errs:
    print(f'\n直線の横偏差誤差: 平均={np.mean(np.abs(errs)):.3f}m '
          f'最大={np.max(np.abs(errs)):.3f}m')
rclpy.shutdown()
