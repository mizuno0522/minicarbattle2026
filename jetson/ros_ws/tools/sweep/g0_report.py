#!/usr/bin/env python3
"""g0_results.jsonl を label×scen で集計する (中央値と範囲)。"""
import json, sys, statistics as st, collections
P = '/home/mizuno/minicarbattle2026/jetson/ros_ws/scratchpad/sweep/g0_results.jsonl'
rows = [json.loads(l) for l in open(P)]
g = collections.OrderedDict()
for r in rows:
    g.setdefault((r['phase'], r['label'], r['scen']), []).append(r)
def med(v):
    v=[x for x in v if isinstance(x,(int,float)) and x==x]
    return st.median(v) if v else float('nan')
print(f"{'phase':5} {'label':18} {'scen':13} {'n':>2} {'3周 中央値 (範囲)':>22} {'lap':>6} {'cte95':>6} {'p10':>6} {'body':>6} {'救済':>4} {'接触':>4} {'脱出':>4} {'rt':>5}")
for (ph, lab, sc), rs in g.items():
    ok = [r['result'] for r in rs if r.get('result')]
    fail = len(rs) - len(ok)
    if not ok:
        print(f'{ph:5} {lab:18} {sc:13} {len(rs):>2} 計測できず ×{fail}'); continue
    sc_s = [r['score_s'] for r in ok if isinstance(r.get('score_s'),(int,float))] or [float('nan')]
    print(f"{ph:5} {lab:18} {sc:13} {len(ok):>2} {med(sc_s):7.2f} ({min(sc_s):.2f}〜{max(sc_s):.2f}) "
          f"{med([r['lap_time_s'] for r in ok]):6.2f} {med([r.get('ref_err_p95',0) for r in ok]):6.3f} "
          f"{med([r.get('clear_p10_m',0) for r in ok]):6.3f} {med([r.get('body_clear_min_m',0) for r in ok]):6.3f} "
          f"{sum(r.get('rescues') or 0 for r in ok):4d} {sum(r.get('contacts') or 0 for r in ok):4d} {sum(r.get('stuck_episodes') or 0 for r in ok):4d} "
          f"{med([r.get('rt_factor',0) for r in ok]):5.2f}" + (f'  計測できず ×{fail}' if fail else ''))
