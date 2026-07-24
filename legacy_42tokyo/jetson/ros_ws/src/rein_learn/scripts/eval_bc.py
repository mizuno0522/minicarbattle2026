#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time
import torch
import torch.nn as nn
import numpy as np
from rl_env import RLenv  # あなたの環境に合わせて調整してね


class BCPolicy(nn.Module):
    def __init__(self, obs_dim=8, act_dim=2):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64),
            nn.Tanh(),
            nn.Linear(64, 64),
            nn.Tanh(),
            nn.Linear(64, act_dim)
        )

    def forward(self, x):
        return self.net(x)


def main():
    # モデルの読み込み
    model = BCPolicy()
    model.load_state_dict(torch.load("models/bc_policy.pth", map_location=torch.device("cpu")))
    model.eval()
    print("Loaded BC policy from models/bc_policy.pth")

    # 環境の初期化
    env = RLenv()
    obs, _ = env.reset()
    print("Evaluation started. Press Ctrl+C to stop.")

    try:
        while True:
            # 観測をTensorに変換
            obs_tensor = torch.from_numpy(obs).float().unsqueeze(0)  # shape: [1, obs_dim]

            # 行動を予測
            with torch.no_grad():
                action = model(obs_tensor).squeeze(0).numpy()

            # 環境に行動を送る
            obs, reward, done, truncated, info = env.step(action)

            if done or truncated:
                print("Episode ended. Resetting...")
                obs, _ = env.reset()

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("Evaluation stopped by user.")

    finally:
        env.close()


if __name__ == "__main__":
    main()
