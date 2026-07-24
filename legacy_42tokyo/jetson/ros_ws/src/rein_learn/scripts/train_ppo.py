#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import gymnasium as gym
from datetime import datetime
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecMonitor
from stable_baselines3.common.callbacks import CheckpointCallback
from rl_env import RLenv

import torch
import torch.nn as nn


# ============================================================
# BC のネットワーク（模倣学習と同じ構造）
# ============================================================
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


# ============================================================
# PPO の policy に BC の重みを流し込む
# ============================================================
def load_bc_into_ppo(model: PPO, bc_path: str):
    bc = BCPolicy()
    bc.load_state_dict(torch.load(bc_path, map_location="cpu"))
    bc.eval()

    # PPO の policy_net の重みを BC の重みで初期化
    with torch.no_grad():
        ppo_layers = model.policy.mlp_extractor.policy_net
        bc_layers = bc.net[:-1]  # 最後の Linear(64→2) は action_net に対応

        # 64→64 の2層をコピー
        for ppo_layer, bc_layer in zip(ppo_layers, bc_layers):
            if isinstance(ppo_layer, nn.Linear) and isinstance(bc_layer, nn.Linear):
                ppo_layer.weight.copy_(bc_layer.weight)
                ppo_layer.bias.copy_(bc_layer.bias)

        # action_net（64→2）をコピー
        model.policy.action_net.weight.copy_(bc.net[-1].weight)
        model.policy.action_net.bias.copy_(bc.net[-1].bias)

    print("Loaded BC weights into PPO policy.")


# ============================================================
# 環境生成
# ============================================================
def make_env():
    def _init():
        env = RLenv()
        return env
    return _init


# ============================================================
# メイン
# ============================================================
def main():
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = os.path.join("logs_rl", timestamp)
    os.makedirs(log_dir, exist_ok=True)

    vec_env = DummyVecEnv([make_env()])
    vec_env = VecMonitor(vec_env, filename=os.path.join(log_dir, "monitor.csv"))

    model = PPO(
        policy="MlpPolicy",
        env=vec_env,
        verbose=1,
        tensorboard_log=os.path.join(log_dir, "tb"),
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.0,
    )

    # ============================================================
    # BC の重みを PPO に流し込む
    # ============================================================
    bc_path = "models/bc_policy.pth"
    if os.path.exists(bc_path):
        load_bc_into_ppo(model, bc_path)
    else:
        print("WARNING: BC policy not found. Starting PPO from scratch.")

    # ============================================================
    # PPO 学習
    # ============================================================
    checkpoint_callback = CheckpointCallback(
        save_freq=50_000,
        save_path=os.path.join(log_dir, "checkpoints"),
        name_prefix="_ppo",
    )

    total_timesteps = 500_000
    model.learn(
        total_timesteps=total_timesteps,
        callback=checkpoint_callback,
        progress_bar=True,
    )

    final_model_path = os.path.join(log_dir, "_ppo")
    model.save(final_model_path)
    print(f"Saved final model to: {final_model_path}")

    vec_env.close()


if __name__ == "__main__":
    main()
