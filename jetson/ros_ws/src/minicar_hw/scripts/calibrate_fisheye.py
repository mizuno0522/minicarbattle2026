#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IMX219-222 Degree 魚眼カメラのキャリブレーションツール (ROS 非依存)。

222 度クラスの超広角では、画面の**中心付近だけ**でボードを撮ると周辺の
歪み係数が全く拘束されない。四隅・上下端までボードを持っていった画像を
必ず含めること (中心だけで解くと周辺で数十 px ずれる)。

使い方:
  1) チェッカーボード(既定 9x6, 25mm)を色々な角度・位置で 20 枚以上撮影
     — うち半分は画面周辺 (四隅・上下端) に写したもの
       python3 calibrate_fisheye.py capture --out ./calib_images
  2) キャリブレーション実行
       python3 calibrate_fisheye.py solve --images ./calib_images \\
           --out ../config/imx219_222deg.yaml
  3) BEV(鳥瞰図)ホモグラフィの作成
       地面に既知寸法の矩形(例: 40cm x 40cm)を置いて 1 枚撮影し、
       4 隅をクリックして実寸を入力する
       python3 calibrate_fisheye.py bev --image ground.png \\
           --out ../../minicar_perception/config/bev_homography.yaml
"""

import argparse
import glob
import os
import sys

import numpy as np
import cv2
import yaml


def gst_pipeline(w=1280, h=720, out_w=1280, out_h=720, fps=30, sensor_id=0):
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} ! "
        f"video/x-raw(memory:NVMM),width={w},height={h},"
        f"format=NV12,framerate={fps}/1 ! "
        f"nvvidconv ! video/x-raw,width={out_w},height={out_h},format=BGRx ! "
        f"videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1"
    )


def open_camera(args):
    if args.device:
        return cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    return cv2.VideoCapture(gst_pipeline(sensor_id=args.sensor_id),
                            cv2.CAP_GSTREAMER)


# ======================================================================
# capture
# ======================================================================
def cmd_capture(args):
    os.makedirs(args.out, exist_ok=True)
    cap = open_camera(args)
    if not cap.isOpened():
        print("カメラを開けません", file=sys.stderr)
        return 1

    pattern = (args.cols, args.rows)
    n = 0
    print("SPACE: 保存 / q: 終了")
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, pattern,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        disp = frame.copy()
        if found:
            cv2.drawChessboardCorners(disp, pattern, corners, found)
        cv2.putText(disp, f"saved={n} found={found}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow('capture', disp)

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if k == ord(' ') and found:
            path = os.path.join(args.out, f"calib_{n:03d}.png")
            cv2.imwrite(path, frame)
            print("saved", path)
            n += 1

    cap.release()
    cv2.destroyAllWindows()
    return 0


# ======================================================================
# solve
# ======================================================================
def cmd_solve(args):
    pattern = (args.cols, args.rows)
    objp = np.zeros((1, pattern[0] * pattern[1], 3), np.float64)
    objp[0, :, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2)
    objp *= args.square_size

    objpoints, imgpoints = [], []
    files = sorted(glob.glob(os.path.join(args.images, '*.png')) +
                   glob.glob(os.path.join(args.images, '*.jpg')))
    if not files:
        print("画像が見つかりません", file=sys.stderr)
        return 1

    shape = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
    for f in files:
        img = cv2.imread(f)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        shape = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(
            gray, pattern,
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if not found:
            print("コーナー検出失敗:", f)
            continue
        cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1), criteria)
        objpoints.append(objp)
        imgpoints.append(corners)

    print(f"有効画像: {len(objpoints)} / {len(files)}")
    if len(objpoints) < 8:
        print("画像が足りません (8枚以上推奨)", file=sys.stderr)
        return 1

    K = np.zeros((3, 3))
    D = np.zeros((4, 1))
    flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC +
             cv2.fisheye.CALIB_CHECK_COND +
             cv2.fisheye.CALIB_FIX_SKEW)
    rms, K, D, _, _ = cv2.fisheye.calibrate(
        objpoints, imgpoints, shape, K, D,
        flags=flags,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
    )
    print(f"RMS = {rms:.4f}")
    print("K =\n", K)
    print("D =", D.ravel())

    data = {
        'image_width': int(shape[0]),
        'image_height': int(shape[1]),
        'camera_name': 'imx219_222deg',
        'distortion_model': 'equidistant',
        'reprojection_error': float(rms),
        'camera_matrix': {'rows': 3, 'cols': 3,
                          'data': [float(v) for v in K.flatten()]},
        'distortion_coefficients': {'rows': 4, 'cols': 1,
                                    'data': [float(v) for v in D.flatten()]},
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print("保存:", args.out)
    return 0


# ======================================================================
# bev  (鳥瞰変換ホモグラフィ)
# ======================================================================
def cmd_bev(args):
    img = cv2.imread(args.image)
    if img is None:
        print("画像を読めません", file=sys.stderr)
        return 1

    pts = []

    def on_mouse(event, x, y, flags, param):  # noqa: ARG001
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x, y))
            print(f"点{len(pts)}: ({x}, {y})")

    cv2.namedWindow('bev')
    cv2.setMouseCallback('bev', on_mouse)
    print("地面上の既知矩形の 4 隅を「左手前→右手前→右奥→左奥」の順にクリック")

    while True:
        disp = img.copy()
        for i, pt in enumerate(pts):
            cv2.circle(disp, pt, 6, (0, 0, 255), -1)
            cv2.putText(disp, str(i + 1), (pt[0] + 8, pt[1]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.imshow('bev', disp)
        k = cv2.waitKey(20) & 0xFF
        if k == ord('q') or len(pts) == 4:
            break
    cv2.destroyAllWindows()

    if len(pts) != 4:
        print("4点必要です", file=sys.stderr)
        return 1

    # BEV 画像の仕様: 1 px = px_per_m の逆数 [m]
    W, H = args.bev_width, args.bev_height
    ppm = args.px_per_m
    w_m, h_m = args.rect_width_m, args.rect_height_m

    # BEV 画像座標系: x 右 / y 下、車両は画像下端中央、前方が上
    cx = W / 2.0
    y_near = H - args.near_offset_px
    dst = np.float32([
        [cx - w_m * ppm / 2.0, y_near],                 # 左手前
        [cx + w_m * ppm / 2.0, y_near],                 # 右手前
        [cx + w_m * ppm / 2.0, y_near - h_m * ppm],     # 右奥
        [cx - w_m * ppm / 2.0, y_near - h_m * ppm],     # 左奥
    ])
    src = np.float32(pts)
    Hmat = cv2.getPerspectiveTransform(src, dst)

    bev = cv2.warpPerspective(img, Hmat, (W, H))
    cv2.imshow('bev_result', bev)
    print("結果確認中。任意のキーで保存")
    cv2.waitKey(0)
    cv2.destroyAllWindows()

    data = {
        'source_width': int(img.shape[1]),
        'source_height': int(img.shape[0]),
        'bev_width': int(W),
        'bev_height': int(H),
        'px_per_m': float(ppm),
        'near_offset_px': int(args.near_offset_px),
        'homography': [float(v) for v in Hmat.flatten()],
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print("保存:", args.out)
    return 0


# ======================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)

    def add_common(p):
        p.add_argument('--cols', type=int, default=9)
        p.add_argument('--rows', type=int, default=6)
        p.add_argument('--device', default=None, help='/dev/video0 等 (未指定なら CSI)')
        p.add_argument('--sensor-id', type=int, default=0)

    pc = sub.add_parser('capture')
    add_common(pc)
    pc.add_argument('--out', default='./calib_images')
    pc.set_defaults(func=cmd_capture)

    ps = sub.add_parser('solve')
    add_common(ps)
    ps.add_argument('--images', default='./calib_images')
    ps.add_argument('--square-size', type=float, default=0.025, help='[m]')
    ps.add_argument('--out', default='imx219_222deg.yaml')
    ps.set_defaults(func=cmd_solve)

    pb = sub.add_parser('bev')
    pb.add_argument('--image', required=True)
    pb.add_argument('--rect-width-m', type=float, default=0.40)
    pb.add_argument('--rect-height-m', type=float, default=0.40)
    pb.add_argument('--bev-width', type=int, default=320)
    pb.add_argument('--bev-height', type=int, default=320)
    pb.add_argument('--px-per-m', type=float, default=160.0)
    pb.add_argument('--near-offset-px', type=int, default=20)
    pb.add_argument('--out', default='bev_homography.yaml')
    pb.set_defaults(func=cmd_bev)

    args = ap.parse_args()
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
