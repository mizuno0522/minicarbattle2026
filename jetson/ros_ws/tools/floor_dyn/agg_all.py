#!/usr/bin/env python3
"""res/*.json (replay_floor.py の出力、走行中 >0.3 m/s のスキャンだけ) を台の時期ごとに集計する。"""
import json, glob, os, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
R = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(HERE, 'res', '*.json')))]


def period(b):
    k = b[:13]
    if k < '20261029_1325': return 'A 旧台 (10/10〜10/29 13:21)'
    if k < '20261029_1500': return 'X 破損前後 (10/29 13:32)'
    return 'B テープ修理 (10/29 15:17〜16:51)'


print(f"読めた本 {len(R)} (sqlite 直読み {sum(r['src'] == 'sqlite' for r in R)})")
for per in sorted({period(r['bag']) for r in R}):
    rs = [r for r in R if period(r['bag']) == per]
    print(f"\n## {per}: {len(rs)} 本、走行中スキャン {sum(r['n_moving'] for r in rs)} / 全 {sum(r['n'] for r in rs)}、走行中で自己位置 OK {sum(r['n_ok'] for r in rs)}")
    why = {}
    for r in rs:
        for k, v in r['why'].items(): why[k] = why.get(k, 0) + v
    print(f"  走行中に地図を使えない内訳: {why}")
    print('| 方式 | 状態 [捨てず,当てた,保持,較正値] | 走路の中の点を消した | 壁の帯 0.06〜0.15 m を消した (1.5 m 以内) | 壁の続きを消した (1.5 m 以内) | 地図の守りで残した (1.5 m 以内) | 地図なしで消した点 (3 m 以内・最短) |')
    print('|---|---|---|---|---|---|---|')
    for n in rs[0]['st']:
        S = lambda k: sum(r['st'][n].get(k, 0) for r in rs)
        stt = np.sum([r['st'][n]['states'] for r in rs], 0).tolist() if n.startswith('動的') else '-'
        s3 = '-'
        if n in rs[0]['s3']:
            a = sum(r['s3'][n][0] for r in rs); b = sum(r['s3'][n][1] for r in rs); c = min(r['s3'][n][2] for r in rs)
            s3 = f"{a} ({b}・{c:.2f} m)" if a else '0'
        print(f"| {n} | {stt} | {S('far_drop')}/{S('far')} ({100 * S('far_drop') / max(1, S('far')):.1f}%) | "
              f"{S('band_drop')}/{S('band')} ({100 * S('band_drop') / max(1, S('band')):.1f}%) ({S('band_drop_near')}) | "
              f"{S('cont_drop')} ({S('cont_drop_near')}) | {S('saved')} ({S('saved_near')}) | {s3} |")
    F = [np.load(os.path.join(HERE, 'fits', 'fits_' + r['bag'] + '.npy')) for r in rs if os.path.exists(os.path.join(HERE, 'fits', 'fits_' + r['bag'] + '.npy'))]
    if F:
        f = np.concatenate(F)
        edge = (np.abs(f[:, 2]) > 3.4) | (np.abs(f[:, 1] - 0.93) > 4.9)
        print(f"  動的 (今の台の値) が走行中に当てた傾き {len(f)} スキャン: pitch 中央 {np.median(f[:, 1]):+.2f} (5〜95% {np.percentile(f[:, 1], 5):+.2f}〜{np.percentile(f[:, 1], 95):+.2f}) deg、"
              f"roll 中央 {np.median(f[:, 2]):+.2f} (5〜95% {np.percentile(f[:, 2], 5):+.2f}〜{np.percentile(f[:, 2], 95):+.2f}) deg、探す範囲の端に張り付き {100 * edge.mean():.1f}%")
    top = sorted(((r['st'][n]['cont_drop_near'], r['bag']) for r in rs for n in r['st'] if n.startswith('動的 (今')), reverse=True)[:3]
    print('  今の台の値で 1.5 m 以内の壁の続きを多く消した本:', top)
