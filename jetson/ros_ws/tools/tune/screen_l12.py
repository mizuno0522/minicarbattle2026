#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
制御因子のスクリーニング (田口の L12 直交表)。

目的: 「どのパラメータが効くのか」を定量化する。
(1+1)-ES は「動かしたら良くなった」しか分からず、効いていない因子まで
探索し続けて時間を捨てる。11 因子を 2 水準で振り、L12 の 12 条件だけ走らせて
各因子の主効果 (寄与) を出す。交互作用は L12 では全体に薄く分散するので、
主効果の大小の判断に使える (スクリーニング用途としての標準的な使い方)。

  python3 screen_l12.py --repeat 2

出力: 因子ごとの効果量 (水準1平均 - 水準2平均) と寄与率、推奨水準。
"""

import argparse
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import sys

WS = '/home/jetson/ros_ws'
PLAN_YAML = f'{WS}/src/minicar_planning/config/planning.yaml'
BACKUP = '/tmp/planning_screen_backup.yaml'
TUNE = f'{WS}/scratchpad/tune'

# 11 因子 x 2 水準。水準は現行値のまわりに「効くはずの幅」で取る。
# A群 (安全余裕) は物理制約なので、緩める側には振らない。
FACTORS = [
    ('v_max',                 1.10, 1.45),   # 速度上限
    ('ay_limit',              1.80, 2.60),   # 横加速度上限
    ('w_reference',           4.00, 8.00),   # 参照ラインへの忠実さ
    ('lookahead_m',           0.38, 0.55),   # Pure Pursuit の先読み
    ('lookahead_speed_gain',  0.12, 0.26),   # 速度に応じた先読み延長
    ('path_length_m',         1.00, 1.45),   # 候補経路の長さ
    ('w_clearance',           0.60, 1.60),   # 壁からの余裕の重み
    ('w_reach',               1.00, 2.20),   # 先まで通れる経路の重み
    ('w_curvature',           0.03, 0.12),   # 曲がりの少なさの重み
    ('w_switch',              0.60, 1.80),   # 経路乗り換えの抑制
    ('tight_clearance_m',     0.22, 0.34),   # 狭所での減速開始幅
]

# L12 (Plackett-Burman) 直交表: 12 行 x 11 列、水準は 1/2
L12 = [
    [1,1,1,1,1,1,1,1,1,1,1],
    [1,1,1,1,1,2,2,2,2,2,2],
    [1,1,2,2,2,1,1,1,2,2,2],
    [1,2,1,2,2,1,2,2,1,1,2],
    [1,2,2,1,2,2,1,2,1,2,1],
    [1,2,2,2,1,2,2,1,2,1,1],
    [2,1,2,2,1,1,2,2,1,2,1],
    [2,1,2,1,2,2,2,1,1,1,2],
    [2,1,1,2,2,2,1,2,2,1,1],
    [2,2,2,1,1,1,1,2,2,1,2],
    [2,2,1,2,1,2,1,1,1,2,2],
    [2,2,1,1,2,1,2,1,2,2,1],
]


def write_params(vec):
    with open(BACKUP) as f:
        text = f.read()
    for name, v in vec.items():
        text = re.sub(rf'^(\s*{name}:)\s*[-0-9.eE]+',
                      lambda m, v=v: f'{m.group(1)} {v:.4f}', text,
                      flags=re.MULTILINE)
    with open(PLAN_YAML, 'w') as f:
        f.write(text)


def run_trial(laps, timeout, tag):
    out = f'/tmp/screen_{tag}.json'
    if os.path.exists(out):
        os.remove(out)
    subprocess.run(['bash', f'{TUNE}/one_trial.sh', str(laps), out, str(timeout)],
                   capture_output=True, text=True, timeout=timeout + 120)
    if not os.path.exists(out):
        return None
    with open(out) as f:
        return json.load(f)


def score(m):
    """速さ (周回タイム) と正確さ (参照誤差) と安全 (接触/スタック) の合成。"""
    if not m['completed']:
        return -100.0                       # 規定周回に届かない = 論外
    return (100.0 * (28.0 / m['lap_time_s'])     # 28秒/周 を 100 点の基準に
            - 250.0 * m['ref_err_mean']
            - 25.0 * m['contacts']
            - 15.0 * m['stucks'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repeat', type=int, default=2)
    ap.add_argument('--laps', type=float, default=2.0)
    ap.add_argument('--timeout', type=float, default=100.0)
    ap.add_argument('--log', default=f'{TUNE}/screen_log.jsonl')
    a = ap.parse_args()

    shutil.copy(PLAN_YAML, BACKUP)
    results = []
    print(f'=== L12 スクリーニング ({len(L12)} 条件 x {a.repeat} 反復) ===',
          flush=True)
    for row_i, row in enumerate(L12, 1):
        vec = {f[0]: (f[1] if lv == 1 else f[2])
               for f, lv in zip(FACTORS, row)}
        write_params(vec)
        scores = []
        for rep in range(a.repeat):
            m = run_trial(a.laps, a.timeout, f'{row_i:02d}_{rep}')
            if m is None:
                continue
            sc = score(m)
            scores.append(sc)
            with open(a.log, 'a') as f:
                f.write(json.dumps({'row': row_i, 'rep': rep, 'levels': row,
                                    'params': vec, 'metrics': m,
                                    'score': sc}) + '\n')
        if not scores:
            print(f'  条件{row_i:2d}: 失敗', flush=True)
            results.append(None)
            continue
        mean = statistics.mean(scores)
        results.append(mean)
        print(f'  条件{row_i:2d}: score={mean:6.1f} '
              f'({" ".join(f"{s:.1f}" for s in scores)})', flush=True)

    shutil.copy(BACKUP, PLAN_YAML)

    # --- 主効果の集計 ---
    print('\n=== 因子の主効果 (水準1平均 - 水準2平均) ===')
    effects = []
    valid = [(r, s) for r, s in zip(L12, results) if s is not None]
    for j, (name, lo, hi) in enumerate(FACTORS):
        s1 = [s for r, s in valid if r[j] == 1]
        s2 = [s for r, s in valid if r[j] == 2]
        if not s1 or not s2:
            continue
        eff = statistics.mean(s1) - statistics.mean(s2)
        effects.append((abs(eff), eff, name, lo, hi))
    total = sum(e[0] for e in effects) or 1.0
    effects.sort(reverse=True)
    print(f'{"因子":24s} {"効果":>7} {"寄与率":>7}  推奨水準')
    for mag, eff, name, lo, hi in effects:
        best = lo if eff > 0 else hi
        print(f'{name:24s} {eff:+7.1f} {100*mag/total:6.1f}%  {best:.3f}')
    with open(f'{TUNE}/screen_effects.json', 'w') as f:
        json.dump([{'factor': n, 'effect': e, 'share': m / total,
                    'recommend': (lo if e > 0 else hi)}
                   for m, e, n, lo, hi in effects], f,
                  ensure_ascii=False, indent=2)
    print(f'\n(planning.yaml は元に戻しました。効果は {TUNE}/screen_effects.json)')


if __name__ == '__main__':
    main()
