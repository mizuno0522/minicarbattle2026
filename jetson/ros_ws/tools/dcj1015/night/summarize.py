#!/usr/bin/env python3
"""night.log を組ごとに集計して Markdown で出す。usage: summarize.py [--no-bag]
成功 = 救済 0 かつ接触 0。成功率は Wilson の 95% 区間つき。タイムは完走 (3 周) した回だけ。
接触の場所は res_*.json の body_contact_xy を 0.5 m のます目で数える。L1 の振れは録画から (l1_weave.py と同じ定義)。"""
import sys, os, re, json, glob, math, collections
import numpy as np
R = '/home/jetson/ros_ws/scratchpad/sim_real1012'
D = os.path.dirname(os.path.abspath(__file__))
DESC = {
    'A': '推奨: ⑤上限 3.0・補償 0.15・w_head 20・ay 5.5・直線 4.0 (m05dcj)',
    'B': 'A を保守的な舵の表で (m05dcj_s0)',
    'C': '⑤上限 2.5 (m05dcj)',
    'D': '⑤上限 2.5・保守的な舵の表',
    'E': 'A で舵の上限 0.90',
    'F': 'A で舵角が増えていない (悲観、m05dcj_weak)',
    'G': 'A で横加速度 5.0',
    'H': 'A で補償 0.13',
    'I': 'A で実現率 0.80',
    'J': '近道・控えめ (直線 3.0・ay 4.5・減速 2.0、補償 0.15・w_head 20)',
    'K': '外周 outer_w_hoio・控えめ (J と同じ値)',
    'L': '近道・速さの上限 1.5 (実機の最初の 1 本)',
}
def wilson(k, n, z=1.96):
    if n == 0: return (float('nan'),) * 2
    p = k / n; d = 1 + z * z / n; c = p + z * z / (2 * n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (c - h) / d, (c + h) / d
def l1(tag):
    try:
        import sqlite3
        from rclpy.serialization import deserialize_message
        from nav_msgs.msg import Odometry
        f = glob.glob(f'{R}/bag_{tag}/*.db3')[0]
        db = sqlite3.connect(f); tp = {n: i for i, n in db.execute('select id,name from topics')}
        o = np.array([(m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in
                      (deserialize_message(d, Odometry) for (d,) in db.execute('select data from messages where topic_id=? order by timestamp', (tp['/sim/odom_truth'],)))])
        L1 = (o[:, 1] < 1.9) & (o[:, 0] > 2.5) & (o[:, 0] < 8.0) & (o[:, 2] > 0.5)
        idx = np.where(L1)[0]; gs = [g for g in np.split(idx, np.where(np.diff(idx) > 5)[0] + 1) if len(g) > 20][1:]
        if not gs: return None
        return min(o[g, 1].min() for g in gs), float(np.median([np.ptp(o[g, 1]) for g in gs]))
    except Exception:
        return None
rows = collections.defaultdict(list)
for line in open(f'{D}/night.log'):
    m = re.match(r'(\w) (\S+) (\S+) (\d+)s (.*)', line.strip())
    if not m: continue
    g, tag = m.group(1), m.group(2)
    try: res = json.load(open(f'{R}/res_{tag}.json'))
    except Exception: res = None
    rows[g].append((tag, res))
use_bag = '--no-bag' not in sys.argv
print(f'# 一晩の N 増し (ダブルカルダン後の近道の速さ上げ)\n\n集計 {sum(len(v) for v in rows.values())} 本。成功 = 救済 0 かつ接触 0。タイムは 3 周を完走した回の 3 周の合計。\n')
print('| 組 | 条件 | N | 成功 | 成功率 (95% 区間) | 救済あり | 3 周 中央 [s] | 10〜90% [s] | 最速 1 周 [s] | すき間 10% 点 [m] | L1 y 最小 / 振れ幅 中央 |')
print('|---|---|---|---|---|---|---|---|---|---|---|')
contacts = {}
for g in sorted(rows):
    rs = rows[g]; n = len(rs)
    ok = [r for _, r in rs if r and r.get('rescues', 1) == 0 and r.get('body_contacts', 1) == 0]
    resc = [r for _, r in rs if r is None or r.get('rescues', 0) > 0]
    fin = [r for _, r in rs if r and len(r.get('lap_times', [])) >= 3]
    tt = np.array([r['lap_times'][2] for r in fin]) if fin else np.array([np.nan])
    laps = [b - a for r in fin for a, b in zip([0] + r['lap_times'][:2], r['lap_times'][:3])][:]
    best = min((r['lap_times'][i] - (r['lap_times'][i - 1] if i else 0) for r in fin for i in range(1, 3)), default=float('nan'))
    cl = np.array([r.get('body_clear_min_m', np.nan) for _, r in rs if r])
    lo, hi = wilson(len(ok), n)
    w = [l1(t) for t, _ in rs] if use_bag else []
    w = [x for x in w if x]
    ws = f'{min(x[0] for x in w):.2f} / {np.median([x[1] for x in w]):.2f}' if w else '—'
    print(f'| {g} | {DESC.get(g, "")} | {n} | {len(ok)} | {100*len(ok)/n:.0f}% ({100*lo:.0f}〜{100*hi:.0f}%) | {len(resc)} | {np.nanmedian(tt):.2f} | {np.nanpercentile(tt,10):.2f}〜{np.nanpercentile(tt,90):.2f} | {best:.2f} | {np.nanpercentile(cl,10):.3f} | {ws} |')
    c = collections.Counter()
    for _, r in rs:
        for xy in (r or {}).get('body_contact_xy', []) or []:
            c[(round(xy[0] * 2) / 2, round(xy[1] * 2) / 2)] += 1
    contacts[g] = c
print('\n## 接触の場所 (0.5 m のます目、回数の多い順)\n')
for g in sorted(contacts):
    if contacts[g]:
        print(f'- {g}: ' + ' '.join(f'({x:.1f}, {y:.1f}) {k}' for (x, y), k in contacts[g].most_common(6)))
print('\n(最速 1 周は 2・3 周目から。1 周目は発進を含む)')
