#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sub8_results.jsonl を構成 (label×scen) ごとにまとめる。

  python3 tools/sweep/sub8_report.py [--md out.md] [--phase P7 ...]
無効 (コース外へ抜けた・計測できず) の判定: 完走していない / 壁余裕 min > 1.0 m / p10 > 1.5 m / 逆走 0.5 s 超 /
走行距離 (平均速度×時間) が 周回数×参照線長 の 93 % 未満 (壁を抜けた近道)。
「安定」は 有効かつ 救済0・車体接触0。1 周 = 3 周の合計 ÷ 3 (1 周目の発進を含む)。
"""
import argparse
import json
import statistics as st
from collections import OrderedDict

ap = argparse.ArgumentParser()
ap.add_argument('--jsonl', default='/home/jetson/ros_ws/scratchpad/sweep/sub8_results.jsonl')
ap.add_argument('--md')
ap.add_argument('--phase', nargs='*')
a = ap.parse_args()

groups = OrderedDict()
for line in open(a.jsonl):
    try:
        r = json.loads(line)
    except Exception:       # noqa: BLE001
        continue
    if a.phase and r.get('phase') not in a.phase:
        continue
    groups.setdefault((r['phase'], r['label'], r['scen']), []).append(r)


def valid(res):
    if not (res and res.get('completed') and res.get('min_clearance_m', 0) <= 1.0
            and (res.get('clear_p10_m') or 0) <= 1.5 and (res.get('wrong_way_s') or 0) <= 0.5):
        return False
    # 近道 (壁抜け) の検出: 実際に走った距離が 周回数×参照線長 の 9 割に満たない
    dist = res.get('speed_mean', 0) * res.get('total_time_s', 0)
    return dist >= 0.93 * res.get('laps', 3) * res.get('lap_len_m', 28.3)


rows = ['| phase | 構成 | シナリオ | 本数 | 有効 | 安定 | 1周 中央値 [最小〜最大] s | 車体接触 | 壁衝突 | 衝突検知 | 壁余裕 min | cte p95 | solve p95 | 負荷 max |',
        '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for (ph, lab, scen), rs in groups.items():
    res = [r['result'] for r in rs]
    ok = [x for x in res if valid(x)]
    stable = [x for x in ok if x['rescues'] == 0 and x.get('body_contacts', 0) == 0]
    laps = [x['lap_time_s'] for x in ok]
    lt = f'{st.median(laps):.2f} [{min(laps):.2f}〜{max(laps):.2f}]' if laps else '—'
    bc = sum(x.get('body_contacts', 0) for x in ok)
    mn = min((x['min_clearance_m'] for x in ok), default=float('nan'))
    e95 = st.median([x['ref_err_p95'] for x in ok if x.get('ref_err_p95') is not None]) if ok else float('nan')
    ld = max(r['loadavg_start'][0] for r in rs)
    wh = sum((x or {}).get('wall_hits', 0) or 0 for x in res)
    col = sum(sum(1 for e in (r.get('stuck') or []) if e.get('kind') == 'collision') for r in rs)
    sp = st.median([x['mppi_solve_p95_ms'] for x in ok if x.get('mppi_solve_p95_ms') is not None]) if ok else float('nan')
    rows.append(f'| {ph} | {lab} | {scen.replace("qualify_", "")} | {len(rs)} | {len(ok)} | {len(stable)} | {lt} | {bc} | {wh} | {col} | {mn:.3f} | {e95:.3f} | {sp:.1f} | {ld:.1f} |')
out = '\n'.join(rows)
print(out)
if a.md:
    open(a.md, 'w').write(out + '\n')
