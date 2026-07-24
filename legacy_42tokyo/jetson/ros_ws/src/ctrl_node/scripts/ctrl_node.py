#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import os
import cv2
import torch
import torch.nn as nn

import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, Range, Imu
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory

# ========= モデル定義（129次元版） =========
class ImageCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv2d(1, 16, 3, padding=1)
        self.conv2 = nn.Conv2d(16, 32, 3, padding=1)
        self.conv3 = nn.Conv2d(32, 64, 3, padding=1)
        self.pool = nn.MaxPool2d(2)
        self.fc = nn.Linear(64 * 4 * 4, 64)

    def forward(self, x):
        x = self.pool(torch.relu(self.conv1(x)))
        x = self.pool(torch.relu(self.conv2(x)))
        x = self.pool(torch.relu(self.conv3(x)))
        x = x.view(x.size(0), -1)
        x = torch.relu(self.fc(x))
        return x


class Sonar1DCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv1d(1, 16, 3, padding=1)
        self.conv2 = nn.Conv1d(16, 32, 3, padding=1)
        self.global_pool = nn.AdaptiveAvgPool1d(1)

    def forward(self, x):
        x = x.unsqueeze(1)
        x = torch.relu(self.conv1(x))
        x = torch.relu(self.conv2(x))
        x = self.global_pool(x)
        return x.squeeze(-1)


class IMU1DCNNWithAttention(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv1d(1, 16, 5, padding=2)
        self.conv2 = nn.Conv1d(16, 32, 5, padding=2)
        self.att_fc = nn.Linear(32, 32)

    def forward(self, x):
        x = x.unsqueeze(1)
        x = torch.relu(self.conv1(x))
        x = torch.relu(self.conv2(x))
        mean_feat = x.mean(dim=2)
        att_weight = torch.sigmoid(self.att_fc(mean_feat))
        x = x * att_weight.unsqueeze(-1)
        x = x.mean(dim=2)
        return x


class SensorFusionBCPolicy(nn.Module):
    def __init__(self):
        super().__init__()
        self.img_cnn = ImageCNN()
        self.sonar_cnn = Sonar1DCNN()
        self.imu_cnn = IMU1DCNNWithAttention()

        self.sonar_gate = nn.Parameter(torch.tensor(1.0))
        self.imu_gate = nn.Parameter(torch.tensor(1.0))
        self.speed_gate = nn.Parameter(torch.tensor(1.0))

        # img(64) + sonar(32) + imu(32) + speed(1) = 129
        self.fc1 = nn.Linear(129, 128)
        self.fc2 = nn.Linear(128, 64)
        self.dropout = nn.Dropout(0.1)

        self.head_steer = nn.Linear(64, 1)
        self.head_throttle = nn.Linear(64, 1)

    def forward(self, img, sonar, imu, speed):
        img_feat = self.img_cnn(img)
        sonar_feat = self.sonar_cnn(sonar)
        imu_feat = self.imu_cnn(imu)

        sonar_feat = sonar_feat * self.sonar_gate
        imu_feat = imu_feat * self.imu_gate
        speed_feat = speed * self.speed_gate

        x = torch.cat([img_feat, sonar_feat, imu_feat, speed_feat], dim=1)

        x = torch.relu(self.fc1(x))
        x = self.dropout(x)
        x = torch.relu(self.fc2(x))
        x = self.dropout(x)

        steer = torch.tanh(self.head_steer(x)).squeeze(-1)
        throttle = torch.sigmoid(self.head_throttle(x)).squeeze(-1)

        return steer, throttle


# ========= 推論ノード =========
class BCPredictNode(Node):
    def __init__(self):
        super().__init__("bc_predict_node")

        self.bridge = CvBridge()

        # バッファ
        self.img = None
        self.sonar = {
            "/sonar/front_center": None,
            "/sonar/front_left": None,
            "/sonar/front_right": None,
            "/sonar/side_left": None,
            "/sonar/side_right": None,
        }
        self.imu_raw = None
        self.imu_ori = None
        self.speed = None

        # スタート制御
        self.run_flag = False
        self.start_time = None

        # モデル読み込み
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = SensorFusionBCPolicy().to(self.device)
        try:
            pkg_share = get_package_share_directory("ctrl_node")  # パッケージ名に合わせて
            model_path = os.path.join(pkg_share, "models", "bc_sensor_fusion_policy.pth")
            self.model.load_state_dict(torch.load(model_path, map_location=self.device))
            self.model.eval()
            self.get_logger().info(f"Model loaded from: {model_path}")
        except Exception as e:
            self.get_logger().error(f"Failed to load model: {e}")
            return

        # サブスクライブ
        self.create_subscription(Image, "/depth_image", self.cb_image, 10)
        # サブスクライブ（sonar）
        for topic in self.sonar.keys():
            self.create_subscription(
                Range,
                topic,
                lambda msg, t=topic: self.cb_sonar(msg, t),
                10
            )

        self.create_subscription(Imu, "/imu/data_raw", self.cb_imu_raw, 10)
        self.create_subscription(Quaternion, "/imu/orientation", self.cb_imu_ori, 10)
        self.create_subscription(Odometry, "/odom", self.cb_odom, 10)

        # /run トピック
        self.create_subscription(Bool, "/run", self.cb_run, 10)

        # 出力
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)

        # 推論タイマー（30Hz）
        self.create_timer(1.0 / 30.0, self.timer_predict)

    # ===== コールバック =====

    def cb_run(self, msg):
        if msg.data and not self.run_flag:
            self.run_flag = True
            self.start_time = self.get_clock().now()
            self.get_logger().info("Run signal received. Starting forward motion...")

    def cb_image(self, msg):
        img16 = self.bridge.imgmsg_to_cv2(msg, "mono16")
        img8 = (img16 / 256).astype(np.uint8)
        img = cv2.resize(img8, (32, 32)).astype(np.float32) / 255.0
        self.img = img[None, :, :]

    def cb_sonar(self, msg, topic_name):
        self.sonar[topic_name] = float(msg.range)

    def cb_imu_raw(self, msg):
        gyro = [
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ]
        accel = [
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        ]
        self.imu_raw = np.array(gyro + accel, dtype=np.float32)

    def cb_imu_ori(self, msg):
        self.imu_ori = np.array(
            [msg.x, msg.y, msg.z, msg.w],
            dtype=np.float32,
        )

    def cb_odom(self, msg):
        self.speed = float(msg.twist.twist.linear.x)

    # ===== 推論 =====

    def timer_predict(self):
        # /run が来ていない → 何もしない
        if not self.run_flag:
            return

        # 100ms 経過していない → 固定前進
        elapsed_ms = (self.get_clock().now() - self.start_time).nanoseconds / 1e6
        if elapsed_ms < 100:
            cmd = Twist()
            cmd.linear.x = 0.2   # スタート加速
            cmd.angular.z = 0.0
            self.pub_cmd.publish(cmd)
            return

        # 推論に必要なデータが揃っていない
        if self.img is None:
            return
        if any(v is None for v in self.sonar.values()):
            return
        if self.imu_raw is None or self.imu_ori is None:
            return
        if self.speed is None:
            return

        # 推論入力作成
        sonar_vec = np.array(
            [self.sonar[k] for k in self.sonar.keys()],
            dtype=np.float32,
        )
        imu_vec = np.concatenate(
            [self.imu_ori, self.imu_raw]
        ).astype(np.float32)

        img_t = torch.tensor(self.img, dtype=torch.float32).unsqueeze(0).to(self.device)
        sonar_t = torch.tensor(sonar_vec, dtype=torch.float32).unsqueeze(0).to(self.device)
        imu_t = torch.tensor(imu_vec, dtype=torch.float32).unsqueeze(0).to(self.device)
        speed_t = torch.tensor([[self.speed]], dtype=torch.float32).to(self.device)

        # 推論
        with torch.no_grad():
            steer, throttle = self.model(img_t, sonar_t, imu_t, speed_t)

        # 出力
        cmd = Twist()
        cmd.angular.z = float(steer.item())
        cmd.linear.x = float(throttle.item())
        self.pub_cmd.publish(cmd)


# ========= main =========
def main(args=None):
    rclpy.init(args=args)
    node = BCPredictNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
