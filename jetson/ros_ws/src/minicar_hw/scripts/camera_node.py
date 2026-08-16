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
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32, String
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
        self._open_capture()

        # ---------------- QoS ----------------
        img_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_img = self.create_publisher(Image, '/camera/image_raw', img_qos)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', 10)
        self.pub_bright = self.create_publisher(Float32, '/camera/brightness', 10)
        self.pub_profile = self.create_publisher(String, '/camera/active_profile', 10)

        self.create_subscription(String, '/camera/exposure_profile',
                                 self.cb_profile, 10)

        self.frame_id = 'camera_optical'
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(1.0, self._publish_profile)

        self.get_logger().info(
            f"CameraNode started (source={self.source}, "
            f"{self.out_w}x{self.out_h}, profile={self.profile})"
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

    # =================================================================
    def tick(self):
        if self.cap is None:
            self._open_capture()
            return

        with self.cap_lock:
            ok, frame = self.cap.read()

        if not ok or frame is None:
            self.get_logger().warn("フレーム取得失敗", throttle_duration_sec=2.0)
            return

        if self.do_undistort:
            if self.map1 is None:
                self._build_undistort_maps(frame.shape[1], frame.shape[0])
            if self.map1 is not None:
                frame = cv2.remap(frame, self.map1, self.map2,
                                  interpolation=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT)

        stamp = self.get_clock().now().to_msg()

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        self.pub_img.publish(msg)

        # 平均輝度: トンネル(暗)/ライトかく乱(明) の一次判定に使う。
        # 画像全体を subscribe せずに済むので zone_estimator が軽くなる。
        small = frame[::8, ::8]
        b = Float32()
        b.data = float(np.mean(small))
        self.pub_bright.publish(b)

        if self.K is not None:
            self.pub_info.publish(self._camera_info(stamp,
                                                    frame.shape[1],
                                                    frame.shape[0]))

    def _camera_info(self, stamp, w, h):
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = w
        info.height = h
        # 補正済みを配信しているときは、その画像に対応する内部パラメータを
        # 出さないと購読側 (BEV 変換など) が二重に歪みを取ってしまう。
        if self.do_undistort and self.newK is not None:
            info.distortion_model = 'plumb_bob'
            info.k = self.newK.flatten().tolist()
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            info.r = np.eye(3).flatten().tolist()
            P = np.zeros((3, 4))
            P[:3, :3] = self.newK
            info.p = P.flatten().tolist()
            return info

        info.distortion_model = 'equidistant'   # 魚眼
        sx = w / float(self.calib_w)
        sy = h / float(self.calib_h)
        K = self.K.copy()
        K[0, :] *= sx
        K[1, :] *= sy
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
