#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IMX219-222 Degree (超広角魚眼 CSI カメラ) 用ノード。Jetson の CSI-0 に直結する。

222 度の魚眼は**ピンホールへ完全には展開できない** (画角 180 度以上は
平面へ投影すると無限遠へ飛ぶ)。そのため:
  - 既定は undistort=false で生の魚眼画像をそのまま配信する。
    lane_detector は BEV ホモグラフィで必要な範囲だけ補正する。
  - undistort=true にする場合は undistort_output_fov_deg (既定 120 度) の
    範囲だけをピンホールへ展開する。ここを 180 度に近づけると周辺が
    極端に引き伸ばされて使い物にならない。

**上部クロップと下部マスク** (crop_top_frac / mask_file):
sensor-mode 4 (1280x720) は魚眼の円の上下を切り落とすので、左右 (コースの壁)
は丸ごと残り、上下だけが落ちる。そのうえで、

  - 画面の**上部**にはコースの外で見物している人や会場の構造物が写る。
    ここは走行に一切使わないので、配信前に切り落として下流に渡さない。
  - 画面の**下部**には自車のシャーシや基板そのものが写り込む。動かない
    のに毎フレーム処理されるだけ無駄で、床色モデルや他車検出の誤検出源
    にもなるため、mask_file の多角形で塗り潰す。

どちらも**配信前**に適用する = 購読側 (lane/arrow/opponent/parking) は
最初から見えない。CameraInfo の cy はクロップぶん上にずれるので、
本ノードが補正して配信する。

★ crop_top_frac を変えたら arrow_detector の roi_top / roi_bottom を
  引き直すこと (割合の基準がクロップ後の高さになるため)。
  対応式は minicar_perception/config/perception.yaml に書いてある。

トンネル(①)とライトかく乱ゾーン(③)への対策として、
オートエクスポージャ(AE)のハンチングを避けられるよう
露出プロファイルを実行時に切り替えられる構成にしている。

  normal : 通常路。露出を中庸に固定し AE の暴れを抑える。
  tunnel : 漆黒シートのトンネル内。露出時間とゲインを上げる。
  bright : ライトかく乱ゾーン。露出を短くして白飛びを防ぐ。

nvarguscamerasrc は実行時に露出を変更できないため、
プロファイル切替時は GStreamer パイプラインを張り直す。
切替には ~0.3 秒かかるので BT 側は区間に入る手前で先行して要求すること。

Publish:
  /camera/image_raw          sensor_msgs/Image  (bgr8)
  /camera/image_raw/compressed sensor_msgs/CompressedImage (jpeg)
                             デバッグ録画 (rosbag) 用。購読者がいる時だけ
                             エンコードするので、録画しなければ負荷ゼロ。
  /camera/camera_info        sensor_msgs/CameraInfo
  /camera/brightness         std_msgs/Float32   平均輝度 0-255
  /camera/active_profile     std_msgs/String

Subscribe:
  /camera/exposure_profile   std_msgs/String    "normal"|"tunnel"|"bright"
"""

import math
import os
import threading

import numpy as np
import cv2
import yaml

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import Bool, Float32, String
from ament_index_python.packages import get_package_share_directory


# 露出プロファイル (nvarguscamerasrc のプロパティ値)
#   exposuretimerange はナノ秒。IMX219 は 13000ns 〜 683709000ns。
EXPOSURE_PROFILES = {
    'normal': {
        'exposuretimerange': '"5000000 20000000"',    # 5ms - 20ms
        'gainrange': '"1 8"',
        'ispdigitalgainrange': '"1 2"',
    },
    'tunnel': {
        'exposuretimerange': '"20000000 40000000"',   # 20ms - 40ms (暗所)
        'gainrange': '"4 16"',
        'ispdigitalgainrange': '"1 4"',
    },
    'bright': {
        'exposuretimerange': '"1000000 8000000"',     # 1ms - 8ms (白飛び防止)
        'gainrange': '"1 4"',
        'ispdigitalgainrange': '"1 1"',
    },
}


def build_csi_pipeline(sensor_id, sensor_mode, cap_w, cap_h, fps,
                       out_w, out_h, flip_method, profile):
    """nvarguscamerasrc の GStreamer パイプライン文字列を生成する。"""
    prof = EXPOSURE_PROFILES.get(profile, EXPOSURE_PROFILES['normal'])
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} sensor-mode={sensor_mode} "
        f"exposuretimerange={prof['exposuretimerange']} "
        f"gainrange={prof['gainrange']} "
        f"ispdigitalgainrange={prof['ispdigitalgainrange']} "
        f"aelock=true awblock=false wbmode=1 tnr-mode=2 ee-mode=0 ! "
        f"video/x-raw(memory:NVMM),width={cap_w},height={cap_h},"
        f"format=NV12,framerate={fps}/1 ! "
        f"nvvidconv flip-method={flip_method} ! "
        f"video/x-raw,width={out_w},height={out_h},format=BGRx ! "
        f"videoconvert ! video/x-raw,format=BGR ! "
        f"appsink drop=true max-buffers=1 sync=false"
    )


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera_node')

        # ---------------- パラメータ ----------------
        self.declare_parameter('source', 'csi')        # csi | v4l2 | video
        self.declare_parameter('sensor_id', 0)
        self.declare_parameter('sensor_mode', 4)       # IMX219 mode4 = 1280x720@60
        self.declare_parameter('capture_width', 1280)
        self.declare_parameter('capture_height', 720)
        self.declare_parameter('capture_fps', 60)
        self.declare_parameter('output_width', 640)
        self.declare_parameter('output_height', 360)
        self.declare_parameter('flip_method', 0)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('initial_profile', 'normal')

        self.declare_parameter('v4l2_device', '/dev/video0')
        self.declare_parameter('video_path', '')

        # 魚眼歪み補正 (計算コストが高いので既定は無効。
        #  lane_detector は BEV ホモグラフィで直接補正するほうが速い)
        self.declare_parameter('undistort', False)
        self.declare_parameter('calibration_file', 'imx219_222deg.yaml')
        # ピンホールへ展開するときの出力画角。180 度以上は原理的に展開でき
        # ないので、魚眼の中心側だけを切り出す。
        self.declare_parameter('undistort_output_fov_deg', 120.0)

        # 上部クロップ (見物人・会場の構造物を下流に渡さない) と
        # 下部マスク (自車のシャーシ・基板の写り込みを消す)。
        self.declare_parameter('crop_top_frac', 0.10)
        self.declare_parameter('crop_bottom_frac', 0.0)
        self.declare_parameter('mask_file', 'camera_mask.yaml')
        # 走行中にカメラが止まっても復帰できるようにする。
        # nvarguscamerasrc / argus デーモンのストールは Jetson の既知の
        # 故障モードで、そうなると cap.read() は False を返し続ける。
        # 30Hz なので 30 回 = 約 1 秒で掴み直す。
        self.declare_parameter('read_fail_limit', 30)
        # デバッグ録画用の JPEG 配信 (台帳 C5: 予選からカメラ + rosbag で録画)。
        # 生の bgr8 640x360@30Hz は 20 MB/s で bag が膨らむので、bag には
        # こちらを入れる。エンコードは購読者がいる時だけ行う。
        self.declare_parameter('compressed_jpeg_quality', 80)
        self.declare_parameter('compressed_rate_hz', 15.0)

        p = self.get_parameter
        self.source = p('source').value
        self.sensor_id = int(p('sensor_id').value)
        self.sensor_mode = int(p('sensor_mode').value)
        self.cap_w = int(p('capture_width').value)
        self.cap_h = int(p('capture_height').value)
        self.fps = int(p('capture_fps').value)
        self.out_w = int(p('output_width').value)
        self.out_h = int(p('output_height').value)
        self.flip = int(p('flip_method').value)
        self.rate = float(p('publish_rate_hz').value)
        self.profile = p('initial_profile').value
        self.do_undistort = bool(p('undistort').value)
        self.undist_fov = math.radians(
            min(170.0, max(20.0, float(p('undistort_output_fov_deg').value))))

        # ---------------- クロップ / マスク ----------------
        # 合計で画像の 8 割を超えて捨てるのは設定ミスとみなす。
        self.crop_top_frac = min(0.6, max(0.0, float(p('crop_top_frac').value)))
        self.crop_bot_frac = min(0.6, max(0.0,
                                          float(p('crop_bottom_frac').value)))
        if self.crop_top_frac + self.crop_bot_frac > 0.8:
            self.get_logger().error(
                f"crop_top_frac + crop_bottom_frac = "
                f"{self.crop_top_frac + self.crop_bot_frac:.2f} は捨てすぎ。"
                f"クロップを無効にした")
            self.crop_top_frac = self.crop_bot_frac = 0.0
        self._crop_top_px = 0        # 実フレーム高さから毎回導く
        self._crop_bot_px = 0
        self._src_h = None           # クロップ前の高さ (CameraInfo に要る)
        self._mask = None            # クロップ後サイズの uint8 マスク
        self._mask_poly = self._load_mask(p('mask_file').value)

        # ---------------- キャリブレーション ----------------
        self.K = None
        self.D = None
        self.map1 = None
        self.map2 = None
        self.newK = None       # 歪み補正後 (ピンホール) の内部パラメータ
        self._load_calibration(p('calibration_file').value)

        # ---------------- キャプチャ ----------------
        self.bridge = CvBridge()
        self.cap = None
        self.cap_lock = threading.Lock()
        self.read_fail_limit = max(1, int(p('read_fail_limit').value))
        self.jpeg_quality = min(100, max(10, int(p('compressed_jpeg_quality').value)))
        comp_rate = max(0.0, float(p('compressed_rate_hz').value))
        # 時刻ではなくフレーム数で間引く (30 Hz 配信で 15 Hz なら 2 枚に 1 枚)。
        # 時刻で間引くとジッタで 3 枚に 1 枚へ落ちることがある (実測 10.7 Hz)。
        self.comp_every = max(1, int(round(self.rate / comp_rate))) if comp_rate > 0 else 1
        self._comp_count = 0
        self._read_fail = 0
        self._ok = False           # 直近のフレームが取れているか
        self._open_capture()

        # ---------------- QoS ----------------
        img_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_img = self.create_publisher(Image, '/camera/image_raw', img_qos)
        self.pub_comp = self.create_publisher(
            CompressedImage, '/camera/image_raw/compressed', img_qos)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', 10)
        self.pub_bright = self.create_publisher(Float32, '/camera/brightness', 10)
        self.pub_profile = self.create_publisher(String, '/camera/active_profile', 10)
        # 健全性。IMU と同じく、下流が「カメラは死んでいる」と判断して
        # 縮退できるようにするための信号 (1Hz)。
        self.pub_health = self.create_publisher(Bool, '/camera/ok', 10)

        self.create_subscription(String, '/camera/exposure_profile',
                                 self.cb_profile, 10)

        self.frame_id = 'camera_optical'
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(1.0, self._publish_profile)

        kept = 1.0 - self.crop_top_frac - self.crop_bot_frac
        self.get_logger().info(
            f"CameraNode started (source={self.source}, "
            f"{self.out_w}x{self.out_h} → 配信 {self.out_w}x"
            f"{int(round(self.out_h * kept))}"
            f" [上{self.crop_top_frac:.2f}/下{self.crop_bot_frac:.2f}をクロップ]"
            f", profile={self.profile})"
        )

    # =================================================================
    def _load_calibration(self, fname):
        try:
            share = get_package_share_directory('minicar_hw')
            path = os.path.join(share, 'config', fname)
            with open(path, 'r') as f:
                calib = yaml.safe_load(f)
            self.K = np.array(calib['camera_matrix']['data'],
                              dtype=np.float64).reshape(3, 3)
            self.D = np.array(calib['distortion_coefficients']['data'],
                              dtype=np.float64).reshape(-1, 1)
            self.calib_w = int(calib['image_width'])
            self.calib_h = int(calib['image_height'])
            self.get_logger().info(f"キャリブレーション読込: {path}")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(
                f"キャリブレーション未読込 ({e})。"
                f"scripts/calibrate_fisheye.py で作成してください。"
            )

    # =================================================================
    # 下部マスク (自車の写り込み)
    # =================================================================
    def _load_mask(self, fname):
        """
        マスク多角形を読む。座標は**クロップ後の画像**の正規化座標 (0..1)。

        ファイルが無いのは異常ではない (マスク無しで走る)。取付が決まって
        から scripts/calibrate_fisheye.py mask で作る。
        """
        if not fname:
            return []
        try:
            share = get_package_share_directory('minicar_hw')
            path = os.path.join(share, 'config', fname)
            with open(path, 'r') as f:
                data = yaml.safe_load(f) or {}
        except FileNotFoundError:
            self.get_logger().info(
                f"マスク未設定 ({fname})。自車の写り込みを消すなら "
                f"calibrate_fisheye.py mask で作成すること")
            return []
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"マスク読込に失敗 ({e})。マスク無しで続行")
            return []

        # マスクの座標はクロップ後の画像基準なので、作ったときと今の
        # crop_top_frac が違うとマスクが上下にずれる。
        made_with = data.get('crop_top_frac')
        if made_with is not None and abs(float(made_with)
                                         - self.crop_top_frac) > 0.005:
            self.get_logger().error(
                f"マスクは crop_top_frac={float(made_with):.3f} で作られたが、"
                f"今は {self.crop_top_frac:.3f}。マスクが上下にずれる。"
                f"calibrate_fisheye.py mask で作り直すこと")

        polys = []
        for poly in data.get('polygons', []):
            pts = [(float(u), float(v)) for u, v in poly]
            if len(pts) >= 3:
                polys.append(pts)
            else:
                self.get_logger().warn(f"頂点が 3 未満の多角形を無視: {pts}")
        self.get_logger().info(f"マスク読込: {path} ({len(polys)} 多角形)")
        return polys

    def _build_mask(self, w, h):
        """クロップ後サイズのマスクを一度だけ作る (255=通す / 0=塗り潰す)。"""
        m = np.full((h, w), 255, np.uint8)
        for pts in self._mask_poly:
            arr = np.array([[int(round(u * w)), int(round(v * h))]
                            for u, v in pts], np.int32)
            cv2.fillPoly(m, [arr], 0)
        covered = 100.0 * (1.0 - float(np.count_nonzero(m)) / (w * h))
        self.get_logger().info(f"マスク生成 {w}x{h} (塗り潰し {covered:.1f}%)")
        return m

    def _crop_and_mask(self, frame):
        """
        上下をクロップし、下部マスクを掛ける。

        戻り値は (クロップ後フレーム, マスク前の平均輝度)。輝度を**マスク前**
        に測るのは、塗り潰した黒がトンネル判定 (dark_brightness_threshold)
        を引きずり下げてしまうため。
        """
        h = frame.shape[0]
        if self._src_h != h:
            # 解像度が変わった (初回 / パイプライン再構築) ので作り直す
            self._src_h = h
            self._crop_top_px = int(round(h * self.crop_top_frac))
            self._crop_bot_px = int(round(h * self.crop_bot_frac))
            self._mask = None
            if self._crop_top_px or self._crop_bot_px:
                self.get_logger().info(
                    f"クロップ: 上 {self._crop_top_px}px / "
                    f"下 {self._crop_bot_px}px → 高さ {h} → "
                    f"{h - self._crop_top_px - self._crop_bot_px}")

        if self._crop_top_px or self._crop_bot_px:
            frame = frame[self._crop_top_px:h - self._crop_bot_px]

        # 平均輝度はマスク前に測る (8 画素間引きで十分)
        brightness = float(np.mean(frame[::8, ::8]))

        if self._mask_poly:
            if self._mask is None or self._mask.shape != frame.shape[:2]:
                self._mask = self._build_mask(frame.shape[1], frame.shape[0])
            frame = cv2.bitwise_and(frame, frame, mask=self._mask)

        return frame, brightness

    def _build_undistort_maps(self, w, h):
        if self.K is None or self.D is None:
            return
        # 較正解像度から現在の出力解像度へスケーリング
        sx = w / float(self.calib_w)
        sy = h / float(self.calib_h)
        K = self.K.copy()
        K[0, :] *= sx
        K[1, :] *= sy
        # 出力はピンホール。222 度の魚眼をそのまま (newK = K で) 展開すると
        # 画角 180 度以上が無限遠へ飛ぶので、中心側 undistort_output_fov_deg
        # だけを写す焦点距離を作る。f_out = (w/2) / tan(fov/2)。
        f_out = (w / 2.0) / math.tan(self.undist_fov / 2.0)
        newK = np.array([[f_out, 0.0, w / 2.0],
                         [0.0, f_out, h / 2.0],
                         [0.0, 0.0, 1.0]], dtype=np.float64)
        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            K, self.D[:4], np.eye(3), newK, (w, h), cv2.CV_16SC2
        )
        self.newK = newK
        self.get_logger().info(
            f"歪み補正マップを生成 (出力画角 "
            f"{math.degrees(self.undist_fov):.0f}deg, f={f_out:.1f}px)")

    # =================================================================
    def _open_capture(self):
        with self.cap_lock:
            if self.cap is not None:
                self.cap.release()
                self.cap = None

            if self.source == 'csi':
                pipeline = build_csi_pipeline(
                    self.sensor_id, self.sensor_mode, self.cap_w, self.cap_h,
                    self.fps, self.out_w, self.out_h, self.flip, self.profile
                )
                self.get_logger().info(f"GStreamer: {pipeline}")
                self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            elif self.source == 'v4l2':
                dev = self.get_parameter('v4l2_device').value
                self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.out_w)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.out_h)
            else:  # video ファイル (オフライン検証用)
                path = self.get_parameter('video_path').value
                self.cap = cv2.VideoCapture(path)

            if not self.cap.isOpened():
                self.get_logger().error("カメラを開けませんでした")
                self.cap = None

    def cb_profile(self, msg: String):
        new = msg.data.strip()
        if new not in EXPOSURE_PROFILES:
            self.get_logger().warn(f"未知の露出プロファイル: {new}")
            return
        if new == self.profile:
            return
        self.get_logger().info(f"露出プロファイル切替: {self.profile} → {new}")
        self.profile = new
        if self.source == 'csi':
            self._open_capture()   # パイプライン再構築 (~0.3s)

    def _publish_profile(self):
        m = String()
        m.data = self.profile
        self.pub_profile.publish(m)

        h = Bool()
        h.data = bool(self._ok)
        self.pub_health.publish(h)
        self._ok = False      # 次の 1 秒でフレームが来なければ false になる

    # =================================================================
    def tick(self):
        if self.cap is None:
            self._open_capture()
            return

        with self.cap_lock:
            ok, frame = self.cap.read()

        if not ok or frame is None:
            # ここで黙って return し続けるのが従来の穴だった。self.cap を
            # None に戻さない限り tick 冒頭の再オープン分岐に入らないので、
            # 一度ストールすると永久に復帰しなかった。
            self._read_fail += 1
            self.get_logger().warn(
                f"フレーム取得失敗 ({self._read_fail}/{self.read_fail_limit})",
                throttle_duration_sec=2.0)
            if self._read_fail >= self.read_fail_limit:
                self.get_logger().error(
                    f"カメラが {self._read_fail} 回連続で読めません → 掴み直します")
                with self.cap_lock:
                    try:
                        self.cap.release()
                    except Exception:       # noqa: BLE001
                        pass
                    self.cap = None
                self._read_fail = 0
            return
        self._read_fail = 0
        self._ok = True

        if self.do_undistort:
            if self.map1 is None:
                self._build_undistort_maps(frame.shape[1], frame.shape[0])
            if self.map1 is not None:
                frame = cv2.remap(frame, self.map1, self.map2,
                                  interpolation=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT)

        # 見物人 (上) と自車の写り込み (下) を配信前に落とす。
        # 歪み補正の**後**に掛けること (補正マップは元サイズで作るため)。
        frame, brightness = self._crop_and_mask(frame)

        stamp = self.get_clock().now().to_msg()

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        self.pub_img.publish(msg)
        self._publish_compressed(frame, msg.header)

        # 平均輝度: トンネル(暗)/ライトかく乱(明) の一次判定に使う。
        # 画像全体を subscribe せずに済むので zone_estimator が軽くなる。
        b = Float32()
        b.data = brightness
        self.pub_bright.publish(b)

        if self.K is not None:
            self.pub_info.publish(self._camera_info(stamp,
                                                    frame.shape[1],
                                                    frame.shape[0]))

    def _publish_compressed(self, frame, header):
        """録画用 JPEG。購読者ゼロならエンコードもしない (制御周期を守る)。"""
        if self.pub_comp.get_subscription_count() == 0:
            return
        self._comp_count += 1
        if self._comp_count % self.comp_every:
            return
        ok, buf = cv2.imencode('.jpg', frame,
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not ok:
            return
        m = CompressedImage()
        m.header = header
        m.format = 'jpeg'
        m.data = buf.tobytes()
        self.pub_comp.publish(m)

    def _camera_info(self, stamp, w, h):
        """
        w / h は**クロップ後**の配信サイズ。内部パラメータはクロップ前の
        高さ (self._src_h) を基準にスケールしてから、cy をクロップぶん
        引き上げる。ここを間違えると BEV も測距も静かにずれる。
        """
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = w
        info.height = h
        # クロップした事実を購読側にも残しておく (幾何は k/p に反映済み)。
        info.roi.x_offset = 0
        info.roi.y_offset = int(self._crop_top_px)
        info.roi.width = int(w)
        info.roi.height = int(h)
        info.roi.do_rectify = False
        src_h = int(self._src_h or h)

        # 補正済みを配信しているときは、その画像に対応する内部パラメータを
        # 出さないと購読側 (BEV 変換など) が二重に歪みを取ってしまう。
        if self.do_undistort and self.newK is not None:
            K = self.newK.copy()
            K[1, 2] -= self._crop_top_px
            info.distortion_model = 'plumb_bob'
            info.k = K.flatten().tolist()
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            info.r = np.eye(3).flatten().tolist()
            P = np.zeros((3, 4))
            P[:3, :3] = K
            info.p = P.flatten().tolist()
            return info

        info.distortion_model = 'equidistant'   # 魚眼
        sx = w / float(self.calib_w)
        sy = src_h / float(self.calib_h)
        K = self.K.copy()
        K[0, :] *= sx
        K[1, :] *= sy
        K[1, 2] -= self._crop_top_px
        info.k = K.flatten().tolist()
        info.d = self.D.flatten().tolist()
        info.r = np.eye(3).flatten().tolist()
        P = np.zeros((3, 4))
        P[:3, :3] = K
        info.p = P.flatten().tolist()
        return info

    def destroy_node(self):
        with self.cap_lock:
            if self.cap is not None:
                self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
