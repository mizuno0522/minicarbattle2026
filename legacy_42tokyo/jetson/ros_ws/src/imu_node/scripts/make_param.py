#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import yaml
import sys
import pandas as pd

def load_data(csv_path):
    df = pd.read_csv(csv_path)
    M = df[['mx', 'my', 'mz']].values.astype(float)
    print(f"Loaded {len(M)} samples")
    return M

def remove_outliers(M, k=3.0):
    """
    外れ値除去（3σルール）
    """
    mean = np.mean(M, axis=0)
    std = np.std(M, axis=0)
    dist = np.linalg.norm((M - mean) / std, axis=1)
    M2 = M[dist < k]
    print(f"Removed {len(M) - len(M2)} outliers")
    return M2

def compute_hard_iron(M):
    """
    ハードアイアン補正（単純平均）
    """
    offset = np.mean(M, axis=0)
    return offset

def compute_soft_iron(M):
    """
    ソフトアイアン補正（共分散 → 固有値分解）
    数値安定化のため固有値をクリップ
    """
    cov = np.cov(M.T)

    eigvals, eigvecs = np.linalg.eig(cov)

    # 数値安定化：負の固有値やゼロをクリップ
    eps = 1e-6
    eigvals_clipped = np.clip(eigvals, eps, None)

    # D^{-1/2}
    D_sqrt_inv = np.diag(1.0 / np.sqrt(eigvals_clipped))

    # 補正行列 A = V * D^{-1/2} * V^T
    A = eigvecs @ D_sqrt_inv @ eigvecs.T

    return A, eigvals, eigvals_clipped

def save_yaml(offset, A, yaml_path):
    data = {
        'mag_offset': offset.tolist(),
        'mag_softiron_matrix': A.tolist()
    }
    with open(yaml_path, 'w') as f:
        yaml.dump(data, f, default_flow_style=False)
    print(f"Saved calibration to {yaml_path}")

def main():
    if len(sys.argv) != 3:
        print("Usage: make_param.py <input.csv> <output.yaml>")
        sys.exit(1)

    csv_path = sys.argv[1]
    yaml_path = sys.argv[2]

    # 1. load
    M = load_data(csv_path)

    # 2. outlier removal
    M = remove_outliers(M)

    # 3. hard iron
    offset = compute_hard_iron(M)

    # 4. soft iron
    A, eigvals, eigvals_clipped = compute_soft_iron(M)

    print("Original eigenvalues:", eigvals)
    print("Clipped eigenvalues:", eigvals_clipped)
    print("Offset (hard iron):", offset)
    print("Correction matrix (soft iron):")
    print(A)

    # 5. save
    save_yaml(offset, A, yaml_path)

if __name__ == "__main__":
    main()
