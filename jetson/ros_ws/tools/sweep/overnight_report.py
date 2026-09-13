#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""overnight_results.jsonl → overnight_report.md (二段判定で候補を順位付け)。"""
import json, os, statistics as st
WS = '/home/jetson/ros_ws'; SW = f'{WS}/scratchpad/sweep'
recs = [json.loads(l) for l in open(f'{SW}/overnight_results.jsonl') if l.strip()]
L = []
def med(v): return round(st.median(v), 3) if v else None
def spread(v): return round(max(v) - min(v), 2) if len(v) > 1 else None
L.append('# ひと晩の錬成 報告 (2026-09-13 夜 → 14 朝)\n')
L.append(f'run 総数 {sum(1 for r in recs if r.get("result") is not None or r.get("phase") in "BC")}。'
         'load = 開始時の load average (1 分)、desk = Firefox 等デスクトップの CPU%。'
         '**desk が 20% を超える run は汚れている可能性あり**。\n')
# Phase A
a = [r for r in recs if r.get('phase') == 'A']
if a:
    L.append('## Phase A: 新基準 (新参照線 + ay 7.2、各 3 本の中央値)\n')
    L.append('| シナリオ | 3周 [s] | 救済 | 接触 | 壁余裕 p10 | cte p95 | 舵ジッタ |\n|---|---|---|---|---|---|---|')
    for k, v in a[-1]['summary'].items():
        L.append(f'| {k} | {v.get("score_s")} | {v.get("rescues")} | {v.get("contacts")} | {v.get("clear_p10_m")} | {v.get("ref_err_p95")} | {v.get("steer_jitter")} |')
    L.append('')
# Phase B
b = [r for r in recs if r.get('phase') == 'B']
if b:
    ok = [r for r in b if r.get('result')]
    laps = sum(r['result']['laps'] for r in ok)
    resc = sum(r['result']['rescues'] for r in ok)
    stuck = sum(r['result'].get('stuck_episodes', 0) for r in ok)
    cont = sum(r['result']['contacts'] for r in ok)
    L.append(f'## Phase B: 耐久 (30 周 × {len(b)} 本、RViz なし)\n')
    L.append(f'- 合計 {laps:.0f} 周: 救済 {resc} 回 (**{resc / max(1, laps) * 100:.1f} 回/100周**)、'
             f'脱出エピソード {stuck} 回 ({stuck / max(1, laps) * 100:.1f} 回/100周)、接触 {cont} 回')
    lt = [r['result']['lap_time_s'] for r in ok]
    L.append(f'- 周回タイム 中央値 {med(lt)} s (範囲 {min(lt) if lt else "-"}〜{max(lt) if lt else "-"})')
    L.append('| 本 | 周 | 時間 [s] | 救済 | 脱出 | 接触 | 壁 min | p10 | cte p95 | 脱出の周 | rt | load | desk |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|')
    for r in b:
        x = r.get('result') or {}
        L.append(f'| {r["i"]} | {x.get("laps")} | {x.get("total_time_s")} | {x.get("rescues")} | {x.get("stuck_episodes")} | {x.get("contacts")} | {x.get("min_clearance_m")} | {x.get("clear_p10_m")} | {x.get("ref_err_p95")} | {",".join(str(s["lap"]) for s in r.get("stuck", []))} | {x.get("rt_factor")} | {r["loadavg_start"][0]} | {r.get("desktop_cpu")} |')
    L.append('')
# Phase C
c = [r for r in recs if r.get('phase') == 'C']
if c:
    L.append('## Phase C: 安定性の掃引 (nocam×4 / full×3 / stuck×3、中央値)\n')
    labels = []
    for r in c:
        if r['label'] not in labels: labels.append(r['label'])
    rows = {}
    for lab in labels:
        rs = [r for r in c if r['label'] == lab]
        ov = rs[0]['overrides']
        row = dict(label=lab, ov=ov)
        for scen in ('qualify_nocam', 'qualify_full', 'qualify_stuck'):
            xs = [r['result'] for r in rs if r['scen'] == scen and r.get('result')]
            n_all = sum(1 for r in rs if r['scen'] == scen)
            row[scen] = dict(n=len(xs), n_all=n_all,
                             score=[x['score_s'] for x in xs],
                             resc=sum(x['rescues'] for x in xs), cont=sum(x['contacts'] for x in xs),
                             p10=med([x.get('clear_p10_m') for x in xs if x.get('clear_p10_m') is not None]),
                             err95=med([x.get('ref_err_p95') for x in xs if x.get('ref_err_p95') is not None]),
                             jit=med([x.get('steer_jitter') for x in xs if x.get('steer_jitter') is not None]),
                             minc=min([x['min_clearance_m'] for x in xs] or [None]) if xs else None,
                             dirty=sum(1 for r in rs if r['scen'] == scen and (r.get('desktop_cpu') or 0) > 20))
        rows[lab] = row
    null = rows.get('C0_null')
    null_spread = spread(null['qualify_nocam']['score']) if null else None
    L.append(f'帰無ペア (C0_null nocam×4) の散らばり: **{null_spread} s**。これ以下のタイム差は判定しない。\n')
    L.append('| 構成 | 上書き | nocam 3周 [s] (中央値 / 範囲) | full | stuck | 救済+接触 (全) | 壁余裕 p10 (nocam) | cte p95 (nocam) | 舵ジッタ | 汚れ run |\n|---|---|---|---|---|---|---|---|---|---|')
    ranked = []
    for lab in labels:
        row = rows[lab]; n = row['qualify_nocam']; f = row['qualify_full']; s_ = row['qualify_stuck']
        bad = sum(row[k]['resc'] + row[k]['cont'] for k in ('qualify_nocam', 'qualify_full', 'qualify_stuck'))
        dirty = sum(row[k]['dirty'] for k in ('qualify_nocam', 'qualify_full', 'qualify_stuck'))
        fmt = lambda d: (f'{med(d["score"])} ({min(d["score"])}〜{max(d["score"])})' if d['score'] else '-')
        L.append(f'| {lab} | `{json.dumps(row["ov"], ensure_ascii=False)}` | {fmt(n)} | {fmt(f)} | {fmt(s_)} | {bad} | {n["p10"]} | {n["err95"]} | {n["jit"]} | {dirty} |')
        ranked.append((bad, -(n['p10'] or 0), n['err95'] or 9, med(n['score']) or 999, lab))
    L.append('')
    L.append('### 二段判定による順位 (a) 救済+接触 0 が必須 → (b) タイム差が帰無の散らばりを超えるか → (c) 壁余裕 p10 と cte p95\n')
    ranked.sort()
    base = med(null['qualify_nocam']['score']) if null else None
    for k, (bad, negp10, err, sc, lab) in enumerate(ranked, 1):
        dt = (round(sc - base, 2) if base and sc != 999 else None)
        verdict = '❌ (a) 落選' if bad else ('タイム差 有意' if (dt is not None and null_spread is not None and abs(dt) > null_spread) else '(b) 同等 → (c) で比較')
        L.append(f'{k}. **{lab}** 救済+接触 {bad} / nocam {sc} s (基準比 {dt:+} s) / p10 {-negp10} / cte p95 {err} — {verdict}')
    L.append('\n採否は人が決める (yaml は自動で変えていない)。候補を採るなら planning.yaml に写して benchmark.py --compare で再確認する。')
open(f'{SW}/overnight_report.md', 'w', encoding='utf-8').write('\n'.join(L))
print('\n'.join(L))
