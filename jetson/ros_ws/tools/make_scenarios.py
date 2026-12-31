#!/usr/bin/env python3
"""回帰の動く場面 (unity/scenarios/*.csv) を、相手の記録から unity/scenarios/moving.yaml の通りに作る。

  python3 jetson/ros_ws/tools/make_scenarios.py            # moving.yaml の全部を書き直す
  python3 jetson/ros_ws/tools/make_scenarios.py --check    # 書き直さずに、今のファイルと同じかだけ見る (違えば 1 で終わる)

相手の記録を録り直したら走らせる。前は場面を手で切って作っていて、記録を録り直しても場面が前の記録のまま残った
(2026-12-28、前の坂道の切れ目の西の端の板を越えていた)。
"""
import argparse
import csv
import math
import os
import sys

import numpy as np
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..'))
SC = os.path.join(REPO, 'unity/scenarios')
COLS = ['t', 'x', 'y', 'yaw', 'v', 'rx', 'ry', 'ryaw', 'rv', 'dist', 'gap_s']
BACK_V, BACK_DT, HOLD_S = -0.5, 0.4, 2000.0


def load(p):
    rows = list(csv.DictReader(open(p)))
    return rows, np.array([[float(r[k]) for k in ('t', 'x', 'y', 'yaw', 'v')] for r in rows])


def fmt(t, x, y, yaw, v):
    return dict(t=f'{t:.3f}', x=f'{x:.3f}', y=f'{y:.3f}', yaw=f'{yaw:.3f}', v=f'{v:.3f}')


def make(spec, rows, A):
    m0 = int(np.argmax(A[:, 4] > 0.0))                                   # 走り出す行
    if spec.get('reverse'):
        N, out = len(A), []
        for i in range(N):
            q = A[N - 1] if i < m0 else A[N - 1 - (i - m0)]
            out.append(fmt(A[i, 0], q[1], q[2], math.atan2(math.sin(q[3] + math.pi), math.cos(q[3] + math.pi)),
                           0.0 if i < m0 else q[4]))
        return out, None
    sx, sy = spec['stop_near']
    tn = A[:, 0] - A[m0, 0]
    cand = np.where(np.abs(tn - float(spec['after_s'])) < 8.0)[0]
    k = int(cand[np.argmin(np.hypot(A[cand, 1] - sx, A[cand, 2] - sy))])  # 止まる行
    e = A[k]
    out = [dict(r) for r in rows[:k + 1]]
    t = e[0]
    for _ in range(int(spec.get('hold_rows', 0))):
        t += 0.1
        out.append(fmt(t, e[1], e[2], e[3], 0.0))
    px, py = e[1], e[2]
    if spec.get('back_m'):
        back = np.vstack([A[:k + 1, 1:3][::-1]])                          # 止まった所から来た道を戻る
        s = np.concatenate([[0.0], np.hypot(*np.diff(back, axis=0).T).cumsum()])
        L = float(spec['back_m'])
        for d in np.append(np.arange(-BACK_V * BACK_DT, L, -BACK_V * BACK_DT), L):
            t += BACK_DT
            px, py = np.interp(d, s, back[:, 0]), np.interp(d, s, back[:, 1])
            out.append(fmt(t, px, py, e[3], BACK_V))
    out.append(fmt(t + HOLD_S, px, py, e[3], 0.0))
    return out, (e[1], e[2], tn[k], math.hypot(e[1] - sx, e[2] - sy))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true')
    a = ap.parse_args()
    cfg = yaml.safe_load(open(os.path.join(SC, 'moving.yaml')))
    rows, A = load(os.path.normpath(os.path.join(SC, cfg['base'])))
    bad = 0
    for name, spec in cfg['scenarios'].items():
        out, info = make(spec, rows, A)
        path = os.path.join(SC, name + '.csv')
        text = ','.join(COLS) + '\n' + ''.join(','.join(r.get(c, '') for c in COLS) + '\n' for r in out)
        same = os.path.exists(path) and open(path).read() == text
        note = '' if info is None else f'止まる所 ({info[0]:.2f}, {info[1]:.2f}) 走り出して {info[2]:.1f} s (stop_near から {info[3]:.3f} m)'
        if a.check:
            bad += not same
            print(f"{'OK' if same else 'NG'}  {name}: {'同じ' if same else '作り直しが要る'} {note}")
        else:
            open(path, 'w').write(text)
            print(f'{name}: {len(out)} 行 {note}')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
