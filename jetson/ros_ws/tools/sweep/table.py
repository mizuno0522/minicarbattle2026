#!/usr/bin/env python3
import json, glob, statistics as st, os
rows = []
for f in sorted(glob.glob('/home/jetson/ros_ws/scratchpad/sweep/sim/*.json')):
    d = json.load(open(f)); runs = [r for r in d['runs'] if r]
    def col(k, fmt='{:.3f}'):
        return ' / '.join(fmt.format(r[k]) for r in runs)
    rows.append((d['label'], d['overrides'], col('score_s', '{:.1f}'), sum(r['contacts'] for r in runs),
                 col('ref_err_p95'), col('clear_p10_m', '{:.2f}'), col('steer_jitter', '{:.4f}'),
                 col('yawrate_jitter'), st.median([r['score_s'] for r in runs])))
print('| 構成 | 上書き | 3周タイム [s] | 接触計 | cte p95 [m] | 壁余裕 p10 [m] | 舵ジッタ | ヨーレートジッタ | 中央値 |')
print('|---|---|---|---|---|---|---|---|---|')
for r in rows:
    print(f'| {r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4]} | {r[5]} | {r[6]} | {r[7]} | {r[8]:.1f} |')
