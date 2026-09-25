#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""night2_results.jsonl を (phase, label, scen) ごとに集計して Markdown の表で出す。

  python3 tools/sweep/night2_report.py [C]      # phase を絞る
"""
import json
import sys
from collections import OrderedDict
from statistics import median

OUT = '/home/jetson/ros_ws/scratchpad/sweep/night2_results.jsonl'
KEYS = [('score_s', 'タイム'), ('lap_time_s', 's/周'), ('min_clearance_m', '後軸min'),
        ('clear_p10_m', '後軸p10'), ('body_clear_min_m', '車体min'), ('body_clear_p10_m', '車体p10'),
        ('ref_err_p95', 'cte95'), ('steer_jitter', '舵jit')]


def main():
    only = sys.argv[1] if len(sys.argv) > 1 else None
    g = OrderedDict()
    for l in open(OUT):
        r = json.loads(l)
        if 'scen' not in r or (only and r['phase'] != only):
            continue
        g.setdefault((r['phase'], r['label'], r['scen']), []).append(r)
    print('| phase | 構成 | シナリオ | n | 救済 | 接触 | 脱出 | 触れた率max | '
          + ' | '.join(k for _, k in KEYS) + ' | タイム範囲 |')
    print('|' + '---|' * (9 + len(KEYS)))
    for (ph, label, scen), rs in g.items():
        ok = [r['result'] for r in rs if r.get('result')]
        if not ok:
            print(f'| {ph} | {label} | {scen} | 0/{len(rs)} | 計測できず |')
            continue

        def med(k):
            v = [x[k] for x in ok if x.get(k) is not None]
            return f'{median(v):.3f}' if v else '—'
        sc = [x['score_s'] for x in ok if x.get('score_s') is not None]
        touch = [x.get('body_touch_frac') for x in ok if x.get('body_touch_frac') is not None]
        print(f'| {ph} | {label} | {scen} | {len(ok)}/{len(rs)} | {sum(x["rescues"] for x in ok)} | '
              f'{sum(x["contacts"] for x in ok)} | {sum(x.get("stuck_episodes") or 0 for x in ok)} | '
              f'{max(touch) if touch else "—"} | '
              + ' | '.join(med(k) for k, _ in KEYS)
              + (f' | {min(sc):.2f}〜{max(sc):.2f} |' if sc else ' | 未完走 |'))


if __name__ == '__main__':
    main()
