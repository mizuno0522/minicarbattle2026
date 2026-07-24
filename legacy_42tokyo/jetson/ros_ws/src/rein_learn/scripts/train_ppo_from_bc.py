#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import torch
import torch.nn as nn
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from rl_env import RLenv  # 同じディレクトリ or PYTHONPATH を通しておく
from bc_train import BCPolicy

def load_bc_into_ppo(model: PPO, bc_path: str):
    bc = BCPolicy()
    bc.load_state_dict(torch.load(bc_path, map_location="cpu"))
    bc.eval()

    # ここでは単純に、PPO の policy の一部を BC のネットで初期化するイメージ
    # policy.net_arch によって構造が変わるので、本番では構造を揃えることが前提。

    with torch.no_grad():
        # feature extractor → mlp_extractor → action_net の順になることが多い
        # ここでは、共有MLP部の重みだけコピーするようなイメージの擬似コード
        #（実際には model.policy.mlp_extractor.policy_net などの構造を print して合わせる）
        pass  # 詳細なマッピングはモデル定義次第

def main():
    # RLenv をラップして VecEnv 化
    def make_env():
        return RLenv()

    env = make_vec_env(make_env, n_envs=1)

    model = PPO(
        "MlpPolicy",
        env,
        verbose=1,
        learning_rate=3e-4,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.0,
    )

    # BC で学習した重みを読み込んで初期化（雛形）
    # 実運用時は policy ネットの構造に合わせてしっかりマッピングする
    # load_bc_into_ppo(model, "models/bc_policy.pth")

    model.learn(total_timesteps=5_000_000)
    model.save("models/ppo_from_bc.zip")
    env.close()

if __name__ == "__main__":
    main()
