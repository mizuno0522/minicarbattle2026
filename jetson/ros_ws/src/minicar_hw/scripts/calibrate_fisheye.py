#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IMX219-222 Degree 魚眼カメラのキャリブレーションツール (ROS 非依存)。

222 度クラスの超広角では、画面の**中心付近だけ**でボードを撮ると周辺の
歪み係数が全く拘束されない。四隅・上下端までボードを持っていった画像を
必ず含めること (中心だけで解くと周辺で数十 px ずれる)。

**ChArUco を強く推奨** (--charuco)。素のチェッカーボードは盤面が全部写って
いないと 1 点も取れないので、いちばん撮りたい画面周辺でことごとく検出に
失敗する。ChArUco は各マスに ID があるので、半分しか写っていなくても
写っているぶんだけ使える。

使い方:
  0) ChArUco ボードを生成して A4 等に**余白なし・等倍**で印刷する
       python3 calibrate_fisheye.py board --out charuco_A4.png
     印刷後、実物のマス目を定規で測って --square-size に入れること
     (プリンタの倍率で必ずずれる。ここがずれると距離が全部ずれる)
  1) 色々な角度・位置で 20 枚以上撮影 — うち半分は画面周辺 (四隅・上下端)
       python3 calibrate_fisheye.py capture --charuco --out ./calib_images
  2) キャリブレーション実行
       python3 calibrate_fisheye.py solve --charuco --images ./calib_images \\
           --square-size 0.025 --out ../config/imx219_222deg.yaml
  3) BEV(鳥瞰図)ホモグラフィの作成
       地面に既知寸法の矩形(例: 40cm x 40cm)を置いて 1 枚撮影し、
       4 隅をクリックして実寸を入力する
       python3 calibrate_fisheye.py bev --image ground.png \\
           --out ../../minicar_perception/config/bev_homography.yaml
  4) 自車の写り込みを消すマスクの作成 (取付が確定してから)
       python3 calibrate_fisheye.py mask --out ../config/camera_mask.yaml

★ 較正できるのは内側 170 度くらいまで。OpenCV の cv2.fisheye は
  projectPoints が x/z を使うので**光軸から 90 度を超える点を表現できない**
  = 原理的に 180 度までのモデル。222 度の外周リングは外挿になる。
  そこまで使いたい場合は cv2.omnidir (opencv_contrib、この機体で利用可) が要る。
"""

import argparse
import glob
import os
import sys

import numpy as np
import cv2
import yaml


def require_display():
    """
    クリックや目視が要るサブコマンドの前に画面の有無を確かめる。

    SSH 越しに実行すると cv2.imshow が例外を投げるだけで理由が分からない。
    Jetson の本体モニタに出すなら DISPLAY=:0 を付けて実行すること。
    """
    if os.environ.get('DISPLAY'):
        return True
    print("画面がありません (DISPLAY 未設定)。このコマンドはクリックが要ります。\n"
          "  Jetson 本体のモニタに出す場合:  DISPLAY=:0 python3 "
          "calibrate_fisheye.py ...\n"
          "  SSH で使う場合:                ssh -X で接続するか、"
          "画像を手元に持ってきて --image で実行する", file=sys.stderr)
    return False


def gst_pipeline(w=1280, h=720, out_w=1280, out_h=720, fps=30, sensor_id=0,
                 sensor_mode=4, flip_method=0):
    # sensor-mode は camera_node (hw_params.yaml) と必ず同じにすること。
    # IMX219 はモードごとに切り出し範囲が違い、画角も焦点距離も変わるので、
    # 別モードで較正した K はそのままでは使えない。
    #
    # ★ flip-method も camera_node と必ず揃えること。ここに入れ忘れていると
    #   (2026-08-16 まで実際に抜けていた) 較正ツールは反転前、camera_node は
    #   反転後の画像を見ることになり、マスクが上下逆に適用される。
    #   K の cx/cy も 180 度回転で (W-cx, H-cy) に変わるので同じ問題が起きる。
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} sensor-mode={sensor_mode} ! "
        f"video/x-raw(memory:NVMM),width={w},height={h},"
        f"format=NV12,framerate={fps}/1 ! "
        f"nvvidconv flip-method={flip_method} ! "
        f"video/x-raw,width={out_w},height={out_h},format=BGRx ! "
        f"videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1"
    )


def open_camera(args):
    if getattr(args, 'device', None):
        return cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    return cv2.VideoCapture(
        gst_pipeline(sensor_id=args.sensor_id,
                     sensor_mode=getattr(args, 'sensor_mode', 4),
                     flip_method=getattr(args, 'flip_method', 0)),
        cv2.CAP_GSTREAMER)


# ======================================================================
# ChArUco
# ======================================================================
# 素のチェッカーボードは「盤面が全部写っていること」が検出の条件なので、
# 魚眼の周辺 (いちばん較正したい場所) で軒並み失敗する。ChArUco は各マスに
# ArUco マーカの ID が入っていて、部分的にしか写っていなくても写っている
# コーナーだけを ID 付きで拾える。cv2.fisheye.calibrate は視野ごとに点数が
# 違っても受理する (実測で確認済み) ので、そのまま渡せる。
ARUCO_DICT = 'DICT_4X4_50'


def make_charuco(args):
    """(dictionary, board) を作る。OpenCV 4.5 系の旧 aruco API を使う。"""
    aruco = cv2.aruco
    dictionary = aruco.Dictionary_get(getattr(aruco, ARUCO_DICT))
    # squaresX/Y はマスの数。チェッカーボードの「内部コーナー数」ではない
    # ので、cols/rows より 1 多い数を渡す。
    board = aruco.CharucoBoard_create(
        args.cols + 1, args.rows + 1,
        args.square_size, args.square_size * args.marker_ratio, dictionary)
    return dictionary, board


def detect_charuco(gray, dictionary, board):
    """
    戻り値: (charuco_corners Nx1x2, charuco_ids Nx1) / 検出ゼロなら (None, None)
    """
    aruco = cv2.aruco
    params = aruco.DetectorParameters_create()
    # 周辺は強く歪むので、マーカ輪郭の「正方形らしさ」の要求を緩める
    params.polygonalApproxAccuracyRate = 0.08
    corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
    if ids is None or len(ids) == 0:
        return None, None
    n, ch_corners, ch_ids = aruco.interpolateCornersCharuco(
        corners, ids, gray, board)
    if n is None or n < 4:
        return None, None
    return ch_corners, ch_ids


def cmd_board(args):
    """印刷用の ChArUco ボード画像を書き出す。"""
    _, board = make_charuco(args)
    nx, ny = args.cols + 1, args.rows + 1
    # 実寸のアスペクト比を保ったまま、指定 DPI 相当の画素数で描く
    px_per_m = args.print_dpi / 0.0254
    w = int(round(nx * args.square_size * px_per_m))
    h = int(round(ny * args.square_size * px_per_m))
    img = board.draw((w, h))
    cv2.imwrite(args.out, img)
    print(f"保存: {args.out}  {nx}x{ny} マス / "
          f"1 マス {args.square_size * 1000:.1f}mm / {w}x{h}px @{args.print_dpi}dpi")
    print("★ 余白なし・倍率100%で印刷し、印刷後に定規でマスを実測して "
          "--square-size に反映すること")
    return 0


# ======================================================================
# capture
# ======================================================================
def cmd_capture(args):
    if not require_display():
        return 1
    os.makedirs(args.out, exist_ok=True)
    cap = open_camera(args)
    if not cap.isOpened():
        print("カメラを開けません", file=sys.stderr)
        return 1

    pattern = (args.cols, args.rows)
    charuco = None
    if args.charuco:
        charuco = make_charuco(args)
    n = 0
    print("SPACE: 保存 / q: 終了")
    # 撮った位置を覚えておき、周辺がちゃんと埋まったか出す
    seen_edge = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        disp = frame.copy()
        if charuco is not None:
            cc, ci = detect_charuco(gray, *charuco)
            found = cc is not None
            npts = 0 if cc is None else len(cc)
            if found:
                cv2.aruco.drawDetectedCornersCharuco(disp, cc, ci, (0, 255, 0))
        else:
            found, corners = cv2.findChessboardCorners(
                gray, pattern,
                cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
            )
            npts = len(corners) if found else 0
            if found:
                cv2.drawChessboardCorners(disp, pattern, corners, found)
        h, w = gray.shape
        cv2.putText(disp, f"saved={n} edge={seen_edge} found={found} pts={npts}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        # 「周辺」の目安として内側 60% の枠を描く。この枠の外に盤面を
        # 出した画像を半分は撮ること。
        cv2.rectangle(disp, (int(w * 0.2), int(h * 0.2)),
                      (int(w * 0.8), int(h * 0.8)), (0, 160, 255), 1)
        cv2.imshow('capture', disp)

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if k == ord(' ') and found:
            path = os.path.join(args.out, f"calib_{n:03d}.png")
            cv2.imwrite(path, frame)
            # 盤面の重心が内側 60% の外なら「周辺の 1 枚」として数える
            pts = cc.reshape(-1, 2) if charuco is not None else corners.reshape(-1, 2)
            mx, my = pts[:, 0].mean() / w, pts[:, 1].mean() / h
            if not (0.2 < mx < 0.8 and 0.2 < my < 0.8):
                seen_edge += 1
            print(f"saved {path}  pts={npts} 重心=({mx:.2f},{my:.2f})")
            n += 1

    cap.release()
    cv2.destroyAllWindows()
    if n and seen_edge < n * 0.3:
        print(f"★ 周辺に写した画像が {seen_edge}/{n} 枚しかない。"
              f"魚眼の歪み係数は周辺のデータでしか決まらないので、"
              f"四隅・上下端に盤面を出した画像を撮り足すこと")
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
    charuco = make_charuco(args) if args.charuco else None
    npts_used = []
    for f in files:
        img = cv2.imread(f)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        shape = gray.shape[::-1]
        if charuco is not None:
            cc, ci = detect_charuco(gray, *charuco)
            # ChArUco は部分可視でも使えるが、少なすぎる視野は姿勢が
            # 決まらず解を悪くするだけなので捨てる。
            if cc is None or len(cc) < args.min_corners:
                print(f"コーナー不足でスキップ: {f} "
                      f"({0 if cc is None else len(cc)} < {args.min_corners})")
                continue
            ids = ci.flatten()
            obj = charuco[1].chessboardCorners[ids].astype(np.float64)
            objpoints.append(obj.reshape(1, -1, 3))
            imgpoints.append(cc.reshape(1, -1, 2).astype(np.float64))
            npts_used.append(len(ids))
            continue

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
        npts_used.append(len(corners))

    print(f"有効画像: {len(objpoints)} / {len(files)}"
          + (f"  (コーナー数 {min(npts_used)}〜{max(npts_used)})"
             if npts_used else ""))
    if len(objpoints) < 8:
        print("画像が足りません (8枚以上推奨)", file=sys.stderr)
        if charuco is None:
            print("素のチェッカーボードは盤面が全部写らないと 1 点も取れない。"
                  "--charuco を使うと部分可視でも拾える。", file=sys.stderr)
        return 1

    def run(flags):
        return cv2.fisheye.calibrate(
            objpoints, imgpoints, shape, np.zeros((3, 3)), np.zeros((4, 1)),
            flags=flags,
            criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                      30, 1e-6))

    base = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_FIX_SKEW
    try:
        rms, K, D, _, _ = run(base + cv2.fisheye.CALIB_CHECK_COND)
    except cv2.error as e:
        # 超広角では CALIB_CHECK_COND が正常なデータでも例外を投げる。
        # 落ちたら外して解き直す (代わりに RMS を必ず確認すること)。
        print(f"CALIB_CHECK_COND で例外 ({str(e).strip().splitlines()[-1]})。\n"
              f"  → CHECK_COND を外して解き直す。RMS を必ず確認すること。")
        rms, K, D, _, _ = run(base)

    print(f"RMS = {rms:.4f}")
    if rms >= 1.0:
        print("★ RMS が 1.0 以上。撮り直すこと (ブレ / 盤面の反り / "
              "square_size の実測ずれ を疑う)")
    # 較正できた画角を出す。222 度に遠く届かないのは正常
    # (OpenCV の魚眼モデルは 180 度までしか表現できないため)。
    r_max = max(float(np.hypot(p.reshape(-1, 2)[:, 0] - K[0, 2],
                               p.reshape(-1, 2)[:, 1] - K[1, 2]).max())
                for p in imgpoints)
    theta = r_max / ((K[0, 0] + K[1, 1]) / 2.0)
    print(f"データが乗っている最大半径 {r_max:.0f}px ≒ 光軸から "
          f"{np.degrees(theta):.0f}度 (画角 {2 * np.degrees(theta):.0f}度相当)")
    print("  これより外側は外挿。BEV と矢印は中心寄りを使うので通常は問題ない。")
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
    if not require_display():
        return 1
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
# mask --auto  (自車の写り込みを時間変化から自動で見つける)
# ======================================================================
def _mask_frames(args):
    """自動提案に使うグレースケール列を集める (クロップ済み)。"""
    frames = []
    if args.from_dir:
        files = sorted(glob.glob(os.path.join(args.from_dir, '*.png')) +
                       glob.glob(os.path.join(args.from_dir, '*.jpg')))
        if not files:
            print(f"{args.from_dir} に画像がありません", file=sys.stderr)
            return None
        for f in files[:args.frames]:
            img = cv2.imread(f)
            if img is not None:
                frames.append(img)
        print(f"{len(frames)} 枚を読み込んだ ({args.from_dir})")
    else:
        cap = open_camera(args)
        if not cap.isOpened():
            print("カメラを開けません", file=sys.stderr)
            return None
        print(f"{args.frames} フレーム撮ります。**車体を動かしてください** "
              f"(押して転がす / 向きを変える)。")
        print("自車は動かず背景だけが動く、という差でマスクを見つけます。")
        for _ in range(15):          # AE が落ち着くまで捨てる
            cap.read()
        for i in range(args.frames):
            ok, f = cap.read()
            if ok:
                frames.append(f)
                if (i + 1) % 20 == 0:
                    print(f"  {i + 1}/{args.frames}", flush=True)
        cap.release()

        # 撮影は人手が要る (車体を動かしてもらう) のに、判定の閾値を
        # 変えるたび撮り直しでは割に合わない。保存しておけば以後は
        # --from-dir で何度でも試せる。
        if getattr(args, 'save_frames', None):
            os.makedirs(args.save_frames, exist_ok=True)
            for i, f in enumerate(frames):
                cv2.imwrite(os.path.join(args.save_frames, f"{i:04d}.png"), f)
            print(f"{len(frames)} 枚を保存: {args.save_frames}\n"
                  f"  やり直すときは撮影不要: --from-dir {args.save_frames}")
    return frames or None


def cmd_mask_auto(args):
    """
    自車の写り込みは車が動いても**画面上で動かない**。逆に背景は動く。
    フレーム間の画素ごとの標準偏差を取り、動かない領域のうち画面下端に
    接しているものを自車とみなして多角形にする。

    クリックが要らないので SSH からでも作れる。結果は必ずプレビュー PNG に
    書き出すので、目で見てから採用すること。
    """
    frames = _mask_frames(args)
    if frames is None:
        return 1
    if len(frames) < 10:
        print(f"フレームが少なすぎます ({len(frames)})", file=sys.stderr)
        return 1

    h0 = frames[0].shape[0]
    crop = int(round(h0 * args.crop_top))
    grays = np.stack([cv2.cvtColor(f[crop:], cv2.COLOR_BGR2GRAY).astype(np.float32)
                      for f in frames])
    h, w = grays.shape[1:]
    print(f"クロップ後 {w}x{h} (上 {crop}px を除去) / {len(frames)} フレーム")

    std = grays.std(axis=0)
    std = cv2.GaussianBlur(std, (9, 9), 0)

    base = frames[len(frames) // 2][crop:]
    s8 = np.clip(std / max(std.max(), 1e-6) * 255.0, 0, 255).astype(np.uint8)

    def dump_diag(note, region=None):
        """失敗時でも「何が動いていないと判定されたか」を目で見られるようにする。

        中止パスで何も残らないと、撮り直しの度に当てずっぽうになる。
        左=元画像 / 中=動きの大きさ / 右=判定された静止領域。
        """
        stdvis = cv2.applyColorMap(s8, cv2.COLORMAP_INFERNO)
        if region is None:
            right = np.zeros_like(base)
        else:
            right = base.copy()
            right[region > 0] = (0, 0, 255)
        cv2.imwrite(args.preview_out, np.hstack([base, stdvis, right]))
        print(f"診断用プレビュー: {args.preview_out} "
              f"(左=元画像 / 中=動きの大きさ / 右={note})", file=sys.stderr)

    # シーンがそもそも動いていないと全面が「自車」になってしまう
    moving = float(np.percentile(std, 75))
    if moving < args.min_motion:
        print(f"背景がほとんど動いていません (std の 75 パーセンタイル "
              f"{moving:.1f} < {args.min_motion})。\n"
              f"  車体を動かしながら撮り直してください。"
              f"静止した場面では自車と背景を区別できません。", file=sys.stderr)
        dump_diag('なし')
        return 1

    # 大津法で「動く/動かない」を分ける
    thr, _ = cv2.threshold(s8, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    static = (s8 <= thr).astype(np.uint8) * 255
    k = np.ones((7, 7), np.uint8)
    static = cv2.morphologyEx(static, cv2.MORPH_OPEN, k)
    static = cv2.morphologyEx(static, cv2.MORPH_CLOSE, k)

    # ★魚眼の外周 (ケラレ) を除く。周辺は暗くコントラストが無いので、背景が
    # どれだけ流れても画素値が変わらず std が小さい = 「静止」と誤判定される。
    # しかもその暗いリングは下端に繋がって自車と一つの連結成分になり、
    # RETR_EXTERNAL の外側輪郭で塗ると内側の実写領域まで巻き込む
    # (2026-08-16 に実際に画面右側が丸ごと黒塗りになった)。
    # 時間平均が暗いままの画素は「そもそも像が来ていない」ので候補から外す。
    mean_img = grays.mean(axis=0)
    usable = (mean_img >= args.min_brightness).astype(np.uint8) * 255
    dark_frac = 1.0 - float(usable.mean()) / 255.0
    print(f"ケラレ除外: 平均輝度 < {args.min_brightness} の画素は候補外 "
          f"(画面の {dark_frac * 100:.0f}%)")
    static = cv2.bitwise_and(static, usable)

    # 自車は必ず画面下端に接している。空や遠景の「動かない」領域を除くため
    # 下端に接する連結成分だけを残す。
    n, lab, stats, _ = cv2.connectedComponentsWithStats(static, 8)
    keep = np.zeros_like(static)
    bottom = lab[h - 1, :]
    for i in set(int(v) for v in np.unique(bottom) if v != 0):
        if stats[i, cv2.CC_STAT_AREA] >= args.min_area_px:
            keep[lab == i] = 255
    if not keep.any():
        print("画面下端に接する静止領域が見つかりません。\n"
              "  自車が写り込んでいないか、逆に車が動いていない可能性があります。",
              file=sys.stderr)
        dump_diag('静止領域 (下端に接するものは無し)', static)
        return 1

    frac = float(keep.mean()) / 255.0
    if frac > args.max_area:
        print(f"提案領域が広すぎます (画面の {frac * 100:.0f}% > "
              f"{args.max_area * 100:.0f}%)。背景の動きが足りないと思われます。\n"
              f"  もっと大きく動かして撮り直すか、--max-area で上限を上げること。",
              file=sys.stderr)
        dump_diag(f'提案領域 ({frac * 100:.0f}%)', keep)
        return 1

    cnts, _ = cv2.findContours(keep, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = []
    for c in sorted(cnts, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(c) < args.min_area_px:
            continue
        # 頂点を間引く (そのままだと数百頂点になり YAML が読みづらい)
        eps = args.simplify * cv2.arcLength(c, True)
        ap = cv2.approxPolyDP(c, eps, True).reshape(-1, 2)
        if len(ap) >= 3:
            polys.append([(int(x), int(y)) for x, y in ap])
    if not polys:
        print("多角形を作れませんでした", file=sys.stderr)
        return 1

    # --- プレビュー: 元画像 / std マップ / 適用結果 を横に並べる ---
    m = np.full((h, w), 255, np.uint8)
    for p in polys:
        cv2.fillPoly(m, [np.array(p, np.int32)], 0)

    # RETR_EXTERNAL は穴を持つ領域 (C 字/リング状) の外側だけを返すので、
    # 塗ると内側の実写領域まで巻き込むことがある。検出領域と塗り結果の
    # 面積を突き合わせて、膨らんでいたら黙って採用しない。
    filled_px = int((m == 0).sum())
    keep_px = int((keep > 0).sum())
    if keep_px and filled_px > keep_px * (1.0 + args.max_fill_growth):
        cv2.imwrite(args.preview_out, np.hstack([
            base, cv2.applyColorMap(s8, cv2.COLORMAP_INFERNO),
            cv2.bitwise_and(base, base, mask=m)]))
        print(f"★ 多角形化で塗り面積が {filled_px / keep_px:.2f} 倍に膨らみました "
              f"(上限 {1.0 + args.max_fill_growth:.2f} 倍)。\n"
              f"  検出領域が C 字/リング状で、外側輪郭が実写部分を囲んでいます。\n"
              f"  保存を中止しました。プレビュー: {args.preview_out}",
              file=sys.stderr)
        return 1
    applied = cv2.bitwise_and(base, base, mask=m)
    stdvis = cv2.applyColorMap(s8, cv2.COLORMAP_INFERNO)
    outlined = base.copy()
    for p in polys:
        cv2.polylines(outlined, [np.array(p, np.int32)], True, (0, 0, 255), 2)
    prev = np.hstack([outlined, stdvis, applied])
    cv2.imwrite(args.preview_out, prev)

    data = {
        'crop_top_frac': float(args.crop_top),
        'image_width': int(w),
        'image_height': int(h),
        'polygons': [[[round(x / w, 5), round(y / h, 5)] for x, y in p]
                     for p in polys],
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        f.write('# camera_node が配信前に塗り潰す領域 (自車の写り込み)。\n'
                '# 座標は「クロップ後の画像」の正規化座標 (0..1)。\n'
                '# calibrate_fisheye.py mask --auto が時間変化から自動生成した。\n'
                '# ★必ずプレビュー PNG を見て確認すること。手直しは mask を\n'
                '#   クリックで実行し直すか、この多角形を直接編集する。\n')
        yaml.safe_dump(data, f, sort_keys=False)

    print(f"保存: {args.out}")
    print(f"  {len(polys)} 多角形 / 頂点 {[len(p) for p in polys]} / "
          f"面積 {frac * 100:.1f}%")
    print(f"プレビュー: {args.preview_out} (左=輪郭 / 中=動きの大きさ / 右=適用後)")
    print("★ BEV が使う手前の路面まで塗っていないか必ず確認すること")
    return 0


# ======================================================================
# mask  (自車の写り込みを塗り潰す多角形)
# ======================================================================
def cmd_mask(args):
    """
    画面下部に写り込む自車 (シャーシ / 基板 / 配線) を囲む多角形を作る。

    座標は camera_node が**クロップした後**の画像の正規化座標で保存する。
    そのため、ここでも同じ crop_top_frac を掛けた絵の上でクリックさせる。
    """
    if args.auto:
        return cmd_mask_auto(args)
    if not require_display():
        return 1
    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            print("画像を読めません", file=sys.stderr)
            return 1
    else:
        cap = open_camera(args)
        if not cap.isOpened():
            print("カメラを開けません", file=sys.stderr)
            return 1
        frame = None
        for _ in range(15):        # AE が落ち着くまで捨てる
            ok, f = cap.read()
            if ok:
                frame = f
        cap.release()
        if frame is None:
            print("フレームを取得できません", file=sys.stderr)
            return 1

    h0 = frame.shape[0]
    crop = int(round(h0 * args.crop_top))
    frame = frame[crop:]
    h, w = frame.shape[:2]
    print(f"クロップ後 {w}x{h} (上 {crop}px を除去)")
    print("左クリック: 頂点追加 / n: この多角形を確定して次へ / "
          "u: 1 つ戻す / s: 保存して終了 / q: 破棄")

    polys, pts = [], []

    def on_mouse(event, x, y, flags, param):  # noqa: ARG001
        if event == cv2.EVENT_LBUTTONDOWN:
            pts.append((x, y))

    cv2.namedWindow('mask')
    cv2.setMouseCallback('mask', on_mouse)

    while True:
        disp = frame.copy()
        # 確定ぶんは実際に塗って見せる (仕上がりがそのまま分かる)
        if polys:
            m = np.full((h, w), 255, np.uint8)
            for p in polys:
                cv2.fillPoly(m, [np.array(p, np.int32)], 0)
            disp = cv2.bitwise_and(disp, disp, mask=m)
        if len(pts) >= 2:
            cv2.polylines(disp, [np.array(pts, np.int32)], False, (0, 0, 255), 2)
        for p in pts:
            cv2.circle(disp, p, 5, (0, 0, 255), -1)
        cv2.putText(disp, f"polys={len(polys)} pts={len(pts)}", (10, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow('mask', disp)

        k = cv2.waitKey(20) & 0xFF
        if k == ord('q'):
            cv2.destroyAllWindows()
            print("破棄しました")
            return 1
        if k == ord('u') and pts:
            pts.pop()
        if k == ord('n'):
            if len(pts) >= 3:
                polys.append(list(pts))
                pts.clear()
            else:
                print("頂点が 3 未満です")
        if k == ord('s'):
            if len(pts) >= 3:
                polys.append(list(pts))
                pts.clear()
            break
    cv2.destroyAllWindows()

    if not polys:
        print("多角形がありません", file=sys.stderr)
        return 1

    data = {
        # camera_node が読み込み時に自分の crop_top_frac と突き合わせる。
        # 食い違っていたら警告が出る (座標の基準が変わってしまうため)。
        'crop_top_frac': float(args.crop_top),
        'image_width': int(w),
        'image_height': int(h),
        'polygons': [[[round(x / w, 5), round(y / h, 5)] for x, y in p]
                     for p in polys],
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        f.write('# camera_node が配信前に塗り潰す領域 (自車の写り込み)。\n'
                '# 座標は「クロップ後の画像」の正規化座標 (0..1)。\n'
                '# scripts/calibrate_fisheye.py mask が生成する。\n')
        yaml.safe_dump(data, f, sort_keys=False)
    covered = sum(cv2.contourArea(np.array(p, np.int32)) for p in polys)
    print(f"保存: {args.out} ({len(polys)} 多角形 / 面積 "
          f"{100.0 * covered / (w * h):.1f}%)")
    return 0


# ======================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)

    def add_board(p):
        # cols/rows は「内部コーナー数」。ChArUco のマス数はこれ +1 になる。
        p.add_argument('--cols', type=int, default=9)
        p.add_argument('--rows', type=int, default=6)
        p.add_argument('--square-size', type=float, default=0.025,
                       help='マス 1 辺の実寸 [m]。★印刷後に実測すること')
        p.add_argument('--marker-ratio', type=float, default=0.75,
                       help='マスに対する ArUco マーカの辺の比')
        p.add_argument('--charuco', action='store_true',
                       help='ChArUco で検出する (魚眼の周辺では必須)')

    def add_camera(p):
        p.add_argument('--device', default=None, help='/dev/video0 等 (未指定なら CSI)')
        p.add_argument('--sensor-id', type=int, default=0)
        p.add_argument('--sensor-mode', type=int, default=4,
                       help='camera_node (hw_params.yaml) と同じ値にすること')
        # 実機は上下逆付けなので既定 2。揃っていないとマスクも K も上下が逆になる。
        p.add_argument('--flip-method', type=int, default=2,
                       help='camera_node (hw_params.yaml) の flip_method と'
                            '同じ値にすること (2 = 180度回転。正立なら 0)')

    pboard = sub.add_parser('board', help='印刷用 ChArUco ボードを生成')
    add_board(pboard)
    pboard.add_argument('--print-dpi', type=float, default=300.0)
    pboard.add_argument('--out', default='charuco_board.png')
    pboard.set_defaults(func=cmd_board)

    pc = sub.add_parser('capture')
    add_board(pc)
    add_camera(pc)
    pc.add_argument('--out', default='./calib_images')
    pc.set_defaults(func=cmd_capture)

    ps = sub.add_parser('solve')
    add_board(ps)
    ps.add_argument('--images', default='./calib_images')
    ps.add_argument('--min-corners', type=int, default=8,
                    help='ChArUco: この数未満しか取れない画像は捨てる')
    ps.add_argument('--out', default='imx219_222deg.yaml')
    ps.set_defaults(func=cmd_solve)

    pm = sub.add_parser('mask', help='自車の写り込みを塗り潰す多角形を作る')
    add_camera(pm)
    pm.add_argument('--image', default=None,
                    help='静止画から作る場合 (未指定ならカメラから 1 枚撮る)')
    pm.add_argument('--crop-top', type=float, default=0.10,
                    help='hw_params.yaml の crop_top_frac と同じ値にすること')
    pm.add_argument('--out', default='camera_mask.yaml')
    # --- 自動提案 (クリック不要。SSH からでも作れる) ---
    pm.add_argument('--auto', action='store_true',
                    help='車体を動かしながら撮り、動かない領域を自車とみなす')
    pm.add_argument('--frames', type=int, default=90,
                    help='--auto で使うフレーム数')
    pm.add_argument('--from-dir', default=None,
                    help='--auto を保存済み画像列から実行する')
    pm.add_argument('--save-frames', default=None,
                    help='撮影したフレームを保存する。閾値を変えて試すときに'
                         ' --from-dir で再利用でき、撮り直しが要らなくなる')
    pm.add_argument('--min-brightness', type=float, default=20.0,
                    help='時間平均輝度がこれ未満の画素は候補外 (魚眼のケラレ除け)')
    pm.add_argument('--max-fill-growth', type=float, default=0.25,
                    help='多角形化で塗り面積がこの割合を超えて増えたら中止')
    pm.add_argument('--preview-out', default='mask_preview.png',
                    help='--auto の確認用 PNG (輪郭 / 動きの大きさ / 適用後)')
    pm.add_argument('--min-motion', type=float, default=6.0,
                    help='背景がこれ未満しか動いていなければ中止')
    pm.add_argument('--max-area', type=float, default=0.45,
                    help='提案がこの割合を超えたら中止')
    pm.add_argument('--min-area-px', type=int, default=400,
                    help='これより小さい領域は無視')
    pm.add_argument('--simplify', type=float, default=0.004,
                    help='輪郭の間引き量 (周長比)')
    pm.set_defaults(func=cmd_mask)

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
