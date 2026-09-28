#!/usr/bin/env python3
"""regress.sh の 1 本を 1 行にまとめる。 regress_sum.py <結果のディレクトリ>...
タイム・周回・自動復帰・接触・止まっていた時間、真値の姿勢から数えたライン通過と車両の申告の一致、逆走、
後ろにつく / 回り込み / 入り直しの回数。"""
import csv, math, os, re, sys
import numpy as np
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f'{REPO}/jetson/ros_ws/src/minicar_sim/scripts')
from course import default_course

c = default_course(True); W = np.asarray(c.center); seg = np.diff(W, axis=0); L = np.linalg.norm(seg, axis=1)
S0 = np.concatenate([[0], np.cumsum(L)[:-1]]); TOT = L.sum()


def proj(x, y):
    p = np.array([x, y]); t = np.clip(((p - W[:-1]) * seg).sum(1) / L ** 2, 0, 1); q = W[:-1] + seg * t[:, None]
    i = np.argmin(np.linalg.norm(q - p, axis=1)); return S0[i] + t[i] * L[i], math.atan2(seg[i, 1], seg[i, 0])


for O in sys.argv[1:]:
    n = os.path.basename(O.rstrip('/'))
    st = open(f'{O}/stack.log', errors='ignore').read()
    host = open(f'{O}/race2_blue.log', errors='ignore').read() if os.path.exists(f'{O}/race2_blue.log') else ''
    laps = re.findall(r'LAP (\d+) 完了\s+time=([\d.]+)s', st)
    fin = re.search(r'予選終了 3周 ([\d.]+)s \(自動復帰 (\d+)回', st)
    ev = lambda p: len(re.findall(p, st))
    line = (f"{n}: {fin[1] if fin else '★未完走'} s ({'/'.join(t for _, t in laps)}) 自動復帰 {fin[2] if fin else '?'} "
            f"| 衝突 {ev('衝突検出')} スタック {ev('スタック検出')} | 車両接触 {host.count('車両接触')} 壁接触 {host.count('壁接触')} "
            f"| 後ろにつく {ev('後ろにつく')} 回り込み {ev('回り込み [(]')} 入り直し {ev('狭い道で前の車')}")
    p = f'{O}/race2_pose_81.csv'
    if os.path.exists(p):
        r = [x for x in csv.DictReader(open(p)) if x['x']]
        mv = [float(x['t']) for x in r if abs(float(x['v'])) > 0.05]
        if mv:
            t0 = mv[0]
            claim = [float(m[1]) - t0 for m in re.finditer(r'\[(\d{10}\.\d+)\] \[lap_counter\]: LAP \d+ 完了', st)]
            u = ps = None; cross = []; rev = 0.0; stop = 0.0
            for x in r:
                t = float(x['t']) - t0
                if t < 0: continue
                if abs(float(x['v'])) < 0.05: stop += 0.1
                s, hd = proj(float(x['x']), float(x['y']))
                if u is None: u = s / TOT; ps = s; continue
                u += ((s - ps + TOT / 2) % TOT - TOT / 2) / TOT; ps = s
                if math.floor(u) > len(cross): cross.append(t)
                dh = math.atan2(math.sin(float(x['yaw']) - hd), math.cos(float(x['yaw']) - hd))
                if abs(dh) > math.radians(120) and float(x['v']) > 0.3: rev += 0.1
                if len(cross) >= 3: break
            ok = len(cross) >= 3 and len(claim) >= 3 and all(abs(a - b) < 1.0 for a, b in zip(cross, claim))
            line += f" | 周回 {'真値と一致' if ok else '★真値と不一致'} 逆走 {rev:.1f} s 停止 {stop:.1f} s"
    print(line)
