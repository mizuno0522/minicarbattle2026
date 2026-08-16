#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
合成カメラ (vehicle_sim の use_camera:=true) 用 BEV ホモグラフィの生成。

実機は魚眼なので calibrate_fisheye.py bev で実測するが、sim のカメラは
内部/外部パラメータが既知のピンホールなので厳密解を書き下せる。
カメラ幾何は minicar_sim/config/sim.yaml を唯一の定義元として読む。

    python3 make_bev_sim.py [--out <path>]

出力: minicar_perception/config/bev_sim.yaml
      (lane_detector / parking_detector に bev_file:=bev_sim.yaml で渡す)

地面 (base_link: X前方, Y左方) → 画像:
    D = X cos(pitch) + h sin(pitch)
    u = cx - f Y / D
    v = cy + f (h cos(pitch) - X sin(pitch)) / D
"""

import argparse
import math
import os

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_YAML = os.path.join(HERE, '..', 'config', 'sim.yaml')
OUT_YAML = os.path.join(HERE, '..', '..',
                        'minicar_perception', 'config', 'bev_sim.yaml')

# BEV の刻み。near_x は「画角の外に落ちない最も手前の距離」で決める
# (下の check_near_x が実際の画角から検証する)。
PPM = 160.0             # px/m
BEV_W, BEV_H = 320, 320
NEAR_OFF = 20           # 車両位置を BEV 下端からこれだけ上に置く
NEAR_X = 0.35           # BEV 下端が表す前方距離 [m]


def load_cam():
    """
    sim.yaml から**配信される画像**の幾何を組み立てる。

    vehicle_sim は cam_height で描いてから上端を cam_crop_top_frac ぶん
    捨てて配信する (実機 camera_node の crop_top_frac と揃えるため)。
    BEV は配信画像の上で解くので、高さと cy をクロップぶん詰める。
    f と cx はクロップの影響を受けない。
    """
    with open(SIM_YAML, 'r') as f:
        d = yaml.safe_load(f)['vehicle_sim']['ros__parameters']
    w = int(d['cam_width'])
    h = int(d['cam_height'])
    fov = math.radians(float(d['cam_fov_deg']))
    crop = int(round(h * float(d.get('cam_crop_top_frac', 0.0))))
    return dict(w=w, h=h - crop, crop_top=crop,
                f=(w / 2.0) / math.tan(fov / 2.0),
                cx=w / 2.0, cy=h / 2.0 - crop, fov=fov,
                pitch=math.radians(float(d['cam_pitch_deg'])),
                height=float(d['cam_mount_height_m']))


def homography(cam, ppm=PPM, bev_w=BEV_W, bev_h=BEV_H,
               near_off=NEAR_OFF, near_x=NEAR_X):
    cp, sp = math.cos(cam['pitch']), math.sin(cam['pitch'])
    f, cx, cy, hgt = cam['f'], cam['cx'], cam['cy'], cam['height']
    y_near = bev_h - near_off
    cx_b = bev_w / 2.0

    # 地面 (X,Y,1) → 画像同次座標
    M = np.array([
        [cx * cp,           -f,  cx * hgt * sp],
        [cy * cp - f * sp,  0.0, (cy * sp + f * cp) * hgt],
        [cp,                0.0, hgt * sp],
    ])
    # BEV 画素 (u,v,1) → 地面 (X,Y,1)
    A = np.array([
        [0.0,        -1.0 / ppm, y_near / ppm + near_x],
        [-1.0 / ppm, 0.0,        cx_b / ppm],
        [0.0,        0.0,        1.0],
    ])
    H = np.linalg.inv(M @ A)
    return H / H[2, 2], y_near, cx_b


def project(cam, X, Y):
    cp, sp = math.cos(cam['pitch']), math.sin(cam['pitch'])
    D = X * cp + cam['height'] * sp
    return (cam['cx'] - cam['f'] * Y / D,
            cam['cy'] + cam['f'] * (cam['height'] * cp - X * sp) / D)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=OUT_YAML)
    args = ap.parse_args()

    cam = load_cam()
    H, y_near, cx_b = homography(cam)

    # --- 検算: BEV画素 → 地面 → 画像 → (H) → BEV画素 ---
    err = 0.0
    for ub in (20, 160, 300):
        for vb in (100, 200, 299):
            Xg = (y_near - vb) / PPM + NEAR_X
            Yg = (cx_b - ub) / PPM
            ui, vi = project(cam, Xg, Yg)
            p = H @ np.array([ui, vi, 1.0])
            p /= p[2]
            err = max(err, math.hypot(p[0] - ub, p[1] - vb))
    print(f'往復誤差 最大 {err:.4f} px')

    # --- 手前側が画角に収まっているか ---
    half_fov = cam['fov'] / 2.0
    visible_half = NEAR_X * math.tan(half_fov)
    bev_half = cx_b / PPM
    print(f'BEV 範囲: X {NEAR_X:.2f}〜{NEAR_X + y_near / PPM:.2f}m / '
          f'Y ±{bev_half:.2f}m')
    print(f'X={NEAR_X:.2f}m で画角に入る横幅: ±{visible_half:.2f}m '
          f'{"(コリドー0.6m幅をカバー)" if visible_half >= 0.30 else "★狭すぎる"}')

    out = {
        'source_width': cam['w'],
        'source_height': cam['h'],
        'bev_width': BEV_W,
        'bev_height': BEV_H,
        'px_per_m': PPM,
        'near_offset_px': NEAR_OFF,
        'near_x_m': NEAR_X,
        'homography': [float(x) for x in H.reshape(-1)],
    }
    path = os.path.abspath(args.out)
    with open(path, 'w') as f:
        f.write('# 合成カメラ (vehicle_sim use_camera:=true) 専用の BEV ホモグラフィ。\n'
                '# minicar_sim/scripts/make_bev_sim.py が sim.yaml のカメラ諸元から生成する。\n'
                '# 手で編集しないこと。実機では calibrate_fisheye.py bev で作った\n'
                '# bev_homography.yaml を使う。\n')
        yaml.safe_dump(out, f, sort_keys=False)
    print('wrote', path)


if __name__ == '__main__':
    main()
