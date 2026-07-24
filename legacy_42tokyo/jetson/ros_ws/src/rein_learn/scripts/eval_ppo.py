#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import time
from stable_baselines3 import PPO
from rl_env.rl_env import RLenv


def find_latest_checkpoint(base_dir="logs_"):
    """
    logs_/ の中から最新の timestamp フォルダを選び、
    その中の checkpoints/ から最新の checkpoint を返す。
    checkpoint が無ければ ppo_minicar_final.zip を返す。
    """

    if not os.path.exists(base_dir):
        raise FileNotFoundError(f"Log directory not found: {base_dir}")

    # timestamp フォルダを取得
    subdirs = [d for d in os.listdir(base_dir)
               if os.path.isdir(os.path.join(base_dir, d))]
    if not subdirs:
        raise FileNotFoundError("No log directories found in logs_/")

    # 最新フォルダを選択（名前順で OK）
    latest_dir = sorted(subdirs)[-1]
    latest_path = os.path.join(base_dir, latest_dir)

    # checkpoint ディレクトリ
    ckpt_dir = os.path.join(latest_path, "checkpoints")

    # checkpoint が存在する場合は最新を選ぶ
    if os.path.exists(ckpt_dir):
        ckpt_files = [f for f in os.listdir(ckpt_dir) if f.endswith(".zip")]
        if ckpt_files:
            latest_ckpt = sorted(ckpt_files)[-1]
            return os.path.join(ckpt_dir, latest_ckpt)

    # fallback: 最終モデル
    final_model = os.path.join(latest_path, "_ppo.zip")
    if os.path.exists(final_model):
        return final_model

    raise FileNotFoundError("No checkpoint or final model found.")


def main():
    # ------------------------------------------------------------
    # 最新 checkpoint を自動選択
    # ------------------------------------------------------------
    model_path = find_latest_checkpoint()

    print(f"Loading model from: {model_path}")
    model = PPO.load(model_path)

    # ------------------------------------------------------------
    # 環境の作成
    # ------------------------------------------------------------
    env = RLenv()

    # ------------------------------------------------------------
    # 評価ループ
    # ------------------------------------------------------------
    obs, _ = env.reset()
    print("Evaluation started. Press Ctrl+C to stop.")

    try:
        while True:
            # PPO で行動を決定
            action, _ = model.predict(obs, deterministic=True)

            # 環境に行動を送る
            obs, reward, done, truncated, info = env.step(action)

            if done or truncated:
                print("Episode ended. Resetting...")
                obs, _ = env.reset()

            # 実機やシミュレーションの安定のため少し待つ
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("Evaluation stopped by user.")

    finally:
        env.close()


if __name__ == "__main__":
    main()
