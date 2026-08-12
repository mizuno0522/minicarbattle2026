#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
経路計画パラメータの自動チューニング ((1+1)-ES / 進化戦略)。

方策そのものを学習させる前に、まず「効くパラメータ」を探索で詰める。
1 試行 = sim を 1 回走らせて eval_run.py で採点する、を繰り返す。
成功した方向にはステップ幅を広げ、失敗したら狭める (Rechenberg の 1/5 則の簡易版)。

長時間まわすための工夫:
  - 1 試行の測定はノイズが乗る (CPU 負荷や初期姿勢のばらつき)。
    ベスト更新の候補は **もう一度走らせて平均で確認**してから採用する。
    これをやらないと「たまたま良かった 1 回」に固定されて探索が死ぬ。
  - ステップ幅に下限と上限を設ける (収束しきって動かなくなるのを防ぐ)。
  - 一定回数улучшение が無ければステップ幅を戻して探索し直す。

  python3 tuner.py --trials 20 --seconds 60

評価 (大きいほど良い):
  進んだ周回数        +100 /周
  参照ラインの誤差    -250 /m   ← 精度重視 (ユーザー方針)
  壁への接近          -25 /回
  スタック            -15 /回
  経路が使えない割合  -40 /割合
"""
import argparse
import copy
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time

WS = '/home/jetson/ros_ws'
PLAN_YAML = f'{WS}/src/minicar_planning/config/planning.yaml'
BACKUP = '/tmp/planning_backup.yaml'
TUNE_DIR = f'{WS}/scratchpad/tune'

# 探索するパラメータ (名前, 下限, 上限, 初期ステップ幅)
SPACE = [
    ('v_max',                0.8,  2.0,  0.15),
    ('ay_limit',             1.5,  3.5,  0.25),
    ('w_reference',          2.0, 10.0,  1.0),
    ('w_clearance',          0.3,  3.0,  0.3),
    ('w_reach',              0.5,  3.0,  0.3),
    ('w_curvature',         0.02,  0.3,  0.04),
    ('w_switch',             0.3,  2.5,  0.3),
    ('safety_margin_m',     0.15, 0.30, 0.02),
    ('min_clearance_m',     0.12, 0.20, 0.015),
    ('path_length_m',        0.9,  1.8,  0.15),
    ('lookahead_m',          0.3,  0.7,  0.06),
    ('lookahead_speed_gain',0.05, 0.35,  0.05),
    ('tight_clearance_m',    0.2,  0.4,  0.03),
]


def read_params():
    import yaml
    with open(PLAN_YAML) as f:
        return yaml.safe_load(f)


def current_vector(doc):
    lp = doc['local_planner']['ros__parameters']
    pf = doc['path_follow_controller']['ros__parameters']
    out = {}
    for name, lo, hi, _ in SPACE:
        src = pf if name.startswith('lookahead') else lp
        out[name] = float(src.get(name, (lo + hi) / 2))
    return out


def write_params(vec):
    """planning.yaml のパラメータ値だけを置き換える (コメントは保つ)。"""
    with open(BACKUP) as f:
        text = f.read()
    for name, v in vec.items():
        import re
        text = re.sub(rf'^(\s*{name}:)\s*[-0-9.eE]+',
                      lambda m, v=v: f'{m.group(1)} {v:.4f}', text,
                      flags=re.MULTILINE)
    with open(PLAN_YAML, 'w') as f:
        f.write(text)


def score(m):
    return (100.0 * m['laps']
            - 250.0 * m['ref_err_mean']
            - 25.0 * m['contacts']
            - 15.0 * m['stucks']
            - 40.0 * (1.0 - m['plan_valid']))


def run_trial(seconds, label):
    out = f'/tmp/trial_{label}.json'
    if os.path.exists(out):
        os.remove(out)
    cmd = ['bash', f'{TUNE_DIR}/one_trial.sh', str(seconds), out]
    subprocess.run(cmd, capture_output=True, text=True, timeout=seconds + 90)
    if not os.path.exists(out):
        return None
    with open(out) as f:
        return json.load(f)


def clamp(vec):
    for name, lo, hi, _ in SPACE:
        vec[name] = max(lo, min(hi, vec[name]))
    return vec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=20)
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--log', default=f'{TUNE_DIR}/tuning_log.jsonl')
    a = ap.parse_args()

    shutil.copy(PLAN_YAML, BACKUP)
    sigma0 = {n: s for n, lo, hi, s in SPACE}
    SIG_MIN = {n: 0.25 * v for n, v in sigma0.items()}
    SIG_MAX = {n: 2.0 * v for n, v in sigma0.items()}
    doc = read_params()
    best = clamp(current_vector(doc))
    sigma = {n: s for n, lo, hi, s in SPACE}

    print('=== 自動チューニング開始 ===')
    print(f'初期パラメータ: ' + ', '.join(f'{k}={v:.3f}' for k, v in best.items()))
    write_params(best)
    m = run_trial(a.seconds, 'init')
    if m is None:
        print('初期試行が失敗しました'); return
    best_score = score(m)
    print(f'[init] score={best_score:7.1f}  {m}')
    with open(a.log, 'a') as f:
        f.write(json.dumps({'trial': 'init', 'params': best,
                            'metrics': m, 'score': best_score}) + '\n')

    n_ok = 0
    since_improve = 0
    status = f'{TUNE_DIR}/status.txt'
    for i in range(1, a.trials + 1):
        cand = copy.deepcopy(best)
        # 3〜5 個のパラメータを同時に動かす (相互作用を拾うため)
        for name in random.sample([s[0] for s in SPACE], random.randint(3, 5)):
            cand[name] += random.gauss(0.0, sigma[name])
        cand = clamp(cand)
        write_params(cand)
        m = run_trial(a.seconds, f'{i:02d}')
        if m is None:
            print(f'[{i:02d}] 試行失敗 (スキップ)')
            continue
        sc = score(m)
        mark = ''
        if sc > best_score:
            # ノイズ対策: もう一度走らせて平均で確認する
            m2 = run_trial(a.seconds, f'{i:02d}c')
            sc2 = score(m2) if m2 else sc
            avg = 0.5 * (sc + sc2)
            if avg > best_score:
                best, best_score, mark = cand, avg, f'  ★更新(確認 {sc2:.1f})'
                n_ok += 1
                since_improve = 0
                for n in sigma:
                    sigma[n] = min(SIG_MAX[n], sigma[n] * 1.15)
            else:
                mark = f'  (確認で棄却 {sc2:.1f})'
                since_improve += 1
                for n in sigma:
                    sigma[n] = max(SIG_MIN[n], sigma[n] * 0.92)
        else:
            since_improve += 1
            for n in sigma:
                sigma[n] = max(SIG_MIN[n], sigma[n] * 0.92)
        # 長く伸び悩んだらステップ幅を戻して探索し直す
        if since_improve >= 40:
            sigma = {n: sigma0[n] for n in sigma0}
            since_improve = 0
            print('      (伸び悩みのためステップ幅をリセット)', flush=True)
        print(f'[{i:02d}] score={sc:7.1f} (best={best_score:7.1f}) '
              f'周回={m["laps"]:.2f} 誤差={m["ref_err_mean"]:.3f}m '
              f'接近={m["contacts"]} スタック={m["stucks"]} '
              f'valid={m["plan_valid"]:.2f}{mark}', flush=True)
        with open(a.log, 'a') as f:
            f.write(json.dumps({'trial': i, 'params': cand, 'metrics': m,
                                'score': sc, 'best': best_score}) + '\n')
        with open(status, 'w') as f:
            f.write(f'trial {i}/{a.trials}  best={best_score:.1f} '
                    f'updates={n_ok}  last={sc:.1f}\n')
        # 途中経過でも最良値を残しておく (中断しても使えるように)
        with open(f'{TUNE_DIR}/best_params.json', 'w') as f:
            json.dump({'score': best_score, 'params': best}, f,
                      ensure_ascii=False, indent=2)

    write_params(best)
    print('=== 完了 ===')
    print(f'最良 score={best_score:.1f}')
    print('最良パラメータ: ' + ', '.join(f'{k}={v:.3f}' for k, v in best.items()))
    print(f'(planning.yaml に書き戻しました。元の値は {BACKUP})')


if __name__ == '__main__':
    main()
