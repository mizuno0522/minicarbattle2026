#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
上位制御因子に絞った詰めの最適化。

L12 スクリーニングで寄与の大きかった因子だけを動かす。
11 次元を平等に振っていた (1+1)-ES と違い、探索空間が小さいので
同じ試行数で遥かに深く探れる。

  python3 refine.py --trials 40

評価はノイズを抑えた固定距離 (2周のタイム) 方式。
ベスト更新の候補は 2 回平均で確認してから採用する (σ≈2.0点)。
"""
import argparse, copy, json, os, random, re, shutil, statistics, subprocess

WS = '/home/jetson/ros_ws'
PLAN = f'{WS}/src/minicar_planning/config/planning.yaml'
BACKUP = '/tmp/planning_refine_backup.yaml'
TUNE = f'{WS}/scratchpad/tune'

# 寄与率の高い因子 + 新設した直線速度 (寄与を作り直した分)
SPACE = [
    ('w_switch',            0.20, 1.20, 0.15),   # 寄与 25% (最大)
    ('w_reference',         4.00,12.00, 1.20),   # 寄与 16%
    ('w_reach',             1.20, 3.20, 0.30),   # 寄与 15%
    ('tight_clearance_m',   0.18, 0.32, 0.02),   # 寄与 13%
    ('v_max_straight',      1.20, 2.30, 0.15),   # 新設 (直線)
    ('v_max',               0.90, 1.60, 0.10),   # コーナー側の上限
    ('ay_limit',            1.60, 3.00, 0.20),
]


def write(vec):
    text = open(BACKUP).read()
    for k, v in vec.items():
        text = re.sub(rf'^(\s*{k}:)\s*[-0-9.eE]+',
                      lambda m, v=v: f'{m.group(1)} {v:.4f}', text,
                      flags=re.MULTILINE)
    open(PLAN, 'w').write(text)


def read_current():
    import yaml
    d = yaml.safe_load(open(PLAN))
    lp = d['local_planner']['ros__parameters']
    return {k: float(lp.get(k, (lo + hi) / 2)) for k, lo, hi, _ in SPACE}


def clamp(v):
    for k, lo, hi, _ in SPACE:
        v[k] = max(lo, min(hi, v[k]))
    return v


def score(m):
    """
    速さ + 正確さ + 安全。

    安全項を入れないと、チューニングは「④滑り板の内側を突っ切る」ような
    速いが危ない解を選んでしまう。左右輪で路面が変わる状態 (straddle) は
    スピンの直接原因なので、いちばん重く見る。
    """
    if not m or not m['completed']:
        return -100.0
    return (100.0 * (28.0 / m['lap_time_s'])
            - 250.0 * m['ref_err_mean']
            - 25.0 * m['contacts'] - 15.0 * m['stucks']
            - 120.0 * m.get('straddle', 0.0)      # 左右で路面が違う (スピン)
            - 60.0 * m.get('on_mu_low', 0.0)      # 低μ路への乗り上げ
            - 40.0 * m.get('on_rough', 0.0))      # でこぼこ道への乗り上げ


def trial(tag, laps=2.0, tmo=100.0):
    out = f'/tmp/refine_{tag}.json'
    if os.path.exists(out):
        os.remove(out)
    subprocess.run(['bash', f'{TUNE}/one_trial.sh', str(laps), out, str(tmo)],
                   capture_output=True, text=True, timeout=tmo + 120)
    return json.load(open(out)) if os.path.exists(out) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=40)
    ap.add_argument('--log', default=f'{TUNE}/refine_log.jsonl')
    a = ap.parse_args()
    shutil.copy(PLAN, BACKUP)
    best = clamp(read_current())
    sig = {k: s for k, lo, hi, s in SPACE}
    sig0 = dict(sig)

    write(best)
    m = trial('init')
    best_s = score(m)
    print(f'[init] score={best_s:6.1f} {m}', flush=True)
    open(a.log, 'a').write(json.dumps(
        {'trial': 'init', 'params': best, 'metrics': m, 'score': best_s}) + '\n')

    stale = 0
    for i in range(1, a.trials + 1):
        cand = copy.deepcopy(best)
        for k in random.sample([s[0] for s in SPACE], random.randint(2, 3)):
            cand[k] += random.gauss(0, sig[k])
        cand = clamp(cand)
        write(cand)
        m = trial(f'{i:02d}')
        s1 = score(m)
        mark = ''
        if s1 > best_s:
            m2 = trial(f'{i:02d}c')
            s2 = score(m2)
            avg = 0.5 * (s1 + s2)
            if avg > best_s:
                best, best_s, mark = cand, avg, f'  ★更新(確認{s2:.1f})'
                stale = 0
                sig = {k: min(sig0[k] * 2, sig[k] * 1.2) for k in sig}
            else:
                mark = f'  (確認で棄却{s2:.1f})'
                stale += 1
        else:
            stale += 1
            sig = {k: max(sig0[k] * 0.3, sig[k] * 0.9) for k in sig}
        if stale >= 12:
            sig = dict(sig0); stale = 0
            print('      (伸び悩みでステップ幅リセット)', flush=True)
        lt = m['lap_time_s'] if m else 0
        er = m['ref_err_mean'] if m else 0
        print(f'[{i:02d}] score={s1:6.1f} (best={best_s:6.1f}) '
              f'{lt:.1f}s/周 誤差={er:.3f}m{mark}', flush=True)
        open(a.log, 'a').write(json.dumps(
            {'trial': i, 'params': cand, 'metrics': m, 'score': s1,
             'best': best_s}) + '\n')
        json.dump({'score': best_s, 'params': best},
                  open(f'{TUNE}/best_refined.json', 'w'), indent=2)

    write(best)
    print('=== 完了 ===')
    print(f'最良 score={best_s:.1f}')
    for k, v in best.items():
        print(f'  {k:22s} {v:.4f}')


if __name__ == '__main__':
    main()
