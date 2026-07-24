#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import torch
import torch.nn as nn
import torch.optim as optim
import numpy as np
import os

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
    data = np.load("models/dataset.npz")
    obs = torch.from_numpy(data["obs"]).float()
    act = torch.from_numpy(data["act"]).float()

    dataset = torch.utils.data.TensorDataset(obs, act)
    loader = torch.utils.data.DataLoader(dataset, batch_size=256, shuffle=True)

    model = BCPolicy()
    optim_ = optim.Adam(model.parameters(), lr=1e-3)
    loss_fn = nn.MSELoss()

    for epoch in range(50):
        total_loss = 0.0
        for batch_obs, batch_act in loader:
            pred = model(batch_obs)
            loss = loss_fn(pred, batch_act)

            optim_.zero_grad()
            loss.backward()
            optim_.step()

            total_loss += loss.item() * len(batch_obs)
        avg_loss = total_loss / len(dataset)
        print(f"Epoch {epoch+1}, loss={avg_loss:.6f}")

    os.makedirs("models", exist_ok=True)
    torch.save(model.state_dict(), "models/bc_policy.pth")
    print("Saved BC policy to models/bc_policy.pth")

if __name__ == "__main__":
    main()
