#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import gymnasium as gym
from gymnasium import spaces
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Bool
import numpy as np
import time
import math


class RLenv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self):
        super().__init__()

        # --- ROS2 Initialization ---
        rclpy.init(args=None)
        self.node = Node("gymnasium_reinforcement_learning_env")

        # --- Publishers ---
        self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.reset_pub = self.node.create_publisher(Bool, "/reset", 10)

        # --- Subscribers ---
        self.odom_sub = self.node.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )

        self.sonar_topics = {
            "front_center": "/sonar/front_center",
            "front_left":   "/sonar/front_left",
            "front_right":  "/sonar/front_right",
            "side_left":    "/sonar/side_left",
            "side_right":   "/sonar/side_right",
        }
        self.latest_sonar = {k: None for k in self.sonar_topics.keys()}

        for key, topic in self.sonar_topics.items():
            self.node.create_subscription(
                Range,
                topic,
                lambda msg, k=key: self.sonar_callback(msg.range, k),
                10
            )

        self.latest_odom = None

        # --- Action space (throttle, steering) ---
        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32),
            high=np.array([1.0,  1.0], dtype=np.float32),
            dtype=np.float32,
        )

        # --- Observation space (normalized 8-dim) ---
        #   [fc, fl, fr, sl, sr, x, y, yaw]
        #   fc..sr: 0〜2m → /2.0 で 0〜1
        #   x,y:    おおよそ -5〜5m を想定 → /5.0 で -1〜1
        #   yaw:    -π〜π → /π で -1〜1
        self.observation_space = spaces.Box(
            low=np.array([0., 0., 0., 0., 0., -1., -1., -1.], dtype=np.float32),
            high=np.array([1., 1., 1., 1., 1.,  1.,  1.,  1.], dtype=np.float32),
            dtype=np.float32,
        )

        self.step_count = 0
        # 学習単位として現実的な長さにする（例: 1000 ステップ）
        self.max_steps = 1_000

    # ---------------------------------------------------------
    # ROS2 callbacks
    # ---------------------------------------------------------
    def odom_callback(self, msg):
        self.latest_odom = msg

    def sonar_callback(self, value, key):
        self.latest_sonar[key] = value

    # ---------------------------------------------------------
    # Gym API: reset
    # ---------------------------------------------------------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self._reset_simulation()
        obs = self._wait_for_observation()
        self.step_count = 0
        return obs, {}

    # ---------------------------------------------------------
    # Gym API: step
    # ---------------------------------------------------------
    def step(self, action):
        self.step_count += 1

        # --- ROS2 command ---
        twist = Twist()
        twist.linear.x = float(action[0])
        twist.angular.z = float(action[1])
        self.cmd_pub.publish(twist)

        # --- observation ---
        obs = self._wait_for_observation()

        # --- reward ---
        reward = self._compute_reward(obs, action)

        # --- done / truncated ---
        done = self._check_done(obs)
        truncated = self.step_count >= self.max_steps

        return obs, reward, done, truncated, {}

    # ---------------------------------------------------------
    # Observation
    # ---------------------------------------------------------
    def _sanitize_distance(self, d_raw, max_dist=2.0):
        # None や Inf の場合は最大値（障害物なし）
        if d_raw is None or np.isinf(d_raw):
            return max_dist

        # 0.0 以下は「衝突扱い」に近づけるため 0.0 とみなす
        if d_raw <= 0.0:
            return 0.0

        # 0.0〜max_dist でクリップ
        return float(np.clip(d_raw, 0.0, max_dist))

    def _wait_for_observation(self):
        timeout = time.time() + 2.0

        while True:
            rclpy.spin_once(self.node, timeout_sec=0.01)

            if (
                self.latest_odom is not None and
                all(v is not None for v in self.latest_sonar.values())
            ):
                break

            if time.time() > timeout:
                print("Warning: observation timeout")
                # 正規化済みの 0 ベクトルを返す
                return np.zeros(8, dtype=np.float32)

        # 距離 [m]
        fc = self._sanitize_distance(self.latest_sonar["front_center"])
        fl = self._sanitize_distance(self.latest_sonar["front_left"])
        fr = self._sanitize_distance(self.latest_sonar["front_right"])
        sl = self._sanitize_distance(self.latest_sonar["side_left"])
        sr = self._sanitize_distance(self.latest_sonar["side_right"])

        # Odom
        x = self.latest_odom.pose.pose.position.x
        y = self.latest_odom.pose.pose.position.y
        q = self.latest_odom.pose.pose.orientation
        yaw = self._quat_to_yaw(q)

        # --- 正規化 ---
        # スケールは「だいたいこの範囲で走るだろう」という仮定で OK
        fc_n = fc / 2.0
        fl_n = fl / 2.0
        fr_n = fr / 2.0
        sl_n = sl / 2.0
        sr_n = sr / 2.0
        x_n = x / 5.0
        y_n = y / 5.0
        yaw_n = yaw / math.pi  # -1〜1

        obs = np.array([fc_n, fl_n, fr_n, sl_n, sr_n, x_n, y_n, yaw_n], dtype=np.float32)
        return obs

    # ---------------------------------------------------------
    # Reward
    # ---------------------------------------------------------
    def _compute_reward(self, obs, action=None):
        # obs は正規化済みなので、元スケールに戻してから使う
        fc_n, fl_n, fr_n, sl_n, sr_n = obs[:5]

        # 元スケールに戻す
        fc = fc_n * 2.0
        fl = fl_n * 2.0
        fr = fr_n * 2.0
        sl = sl_n * 2.0
        sr = sr_n * 2.0

        reward = 0.0

        target = 0.25
        too_close = 0.15
        too_far = 1.00

        # 左壁との距離誤差
        err = (sl - target) / 0.3
        reward -= abs(err)

        # 近すぎ / 遠すぎ
        if sl < too_close:
            reward -= 2.0
        if sl > too_far:
            reward -= 0.5

        # 前方安全
        d_front = min(fc, fl, fr)
        if d_front < 0.15:
            reward -= 2.0

        # 右側近すぎ（内側寄り）
        if sr < 0.15:
            reward -= 1.0

        # steering の滑らかさ
        if action is not None:
            reward -= 0.05 * abs(float(action[1]))

        # 前進ボーナス
        reward += 0.5

        # --- 全体スケールを緩める ---
        # PPO が扱いやすいように、報酬を弱める
        reward *= 0.2

        return reward

    # ---------------------------------------------------------
    # Done
    # ---------------------------------------------------------
    def _check_done(self, obs):
        fc_n, fl_n, fr_n, sl_n, sr_n = obs[:5]

        # 元スケール
        fc = fc_n * 2.0
        fl = fl_n * 2.0
        fr = fr_n * 2.0
        sl = sl_n * 2.0
        sr = sr_n * 2.0

        threshold = 0.05

        below_threshold = {
            "front_center": fc <= threshold,
            "front_left":   fl <= threshold,
            "front_right":  fr <= threshold,
            "side_left":    sl <= threshold,
            "side_right":   sr <= threshold,
        }

        if any(below_threshold.values()):
            print("[DONE] collision triggered:")
            print("  front_center: {:.3f} m {}".format(fc, "<-- below threshold" if below_threshold["front_center"] else ""))
            print("  front_left:   {:.3f} m {}".format(fl, "<-- below threshold" if below_threshold["front_left"] else ""))
            print("  front_right:  {:.3f} m {}".format(fr, "<-- below threshold" if below_threshold["front_right"] else ""))
            print("  side_left:    {:.3f} m {}".format(sl, "<-- below threshold" if below_threshold["side_left"] else ""))
            print("  side_right:   {:.3f} m {}".format(sr, "<-- below threshold" if below_threshold["side_right"] else ""))
            return True

        return False

    # ---------------------------------------------------------
    # Simulation reset
    # ---------------------------------------------------------
    def _reset_simulation(self):
        msg = Bool()
        msg.data = True
        self.reset_pub.publish(msg)

        # reset 直後はセンサー更新待ち
        time.sleep(1.0)

        self.latest_odom = None
        for k in self.latest_sonar.keys():
            self.latest_sonar[k] = None

    # ---------------------------------------------------------
    # Quaternion → yaw
    # ---------------------------------------------------------
    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    # ---------------------------------------------------------
    # Close
    # ---------------------------------------------------------
    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
