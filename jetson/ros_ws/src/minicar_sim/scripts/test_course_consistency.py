#!/usr/bin/env python3
"""コース (course.py の壁) と、そこから作るデータが食い違っていないかを確かめる (ROS 不要)。

  python3 jetson/ros_ws/src/minicar_sim/scripts/test_course_consistency.py        # 食い違いがあれば 1 で終わる
  python3 .../test_course_consistency.py -v                                        # 全部の値を出す

壁 (WALLS_M) を直したのに、参照線・相手の記録・回帰の場面・Unity の course.json を作り直し忘れると、
sim で走らせるまで気づかない (2026-12-27 に坂道の切れ目を 6.41〜7.46 に直したとき、route_attack.yaml・
相手の記録・動く場面 8 本が前の切れ目のまま残り、attack の単独が坂道の西の端の板に当たって止まっていた)。
走らせずに、線と壁の幾何だけで見つける。

確かめること:
  1. 使っている参照線 (USED_ROUTES) が壁を横切らず、壁から MIN_ROUTE_CLEAR_M 以上離れている。ほかの線は横切りだけ見る (警告)
     実車の予選で使う線 (REAL_ROUTES) は、曲がりが車の上限 (vehicle_m05real.yaml) を超えないことも見る。
     超えると route_guide が起動を断り、sim の車は線なしで走り出して壁に当たる (2026-12-28 の outer_u)
  2. 相手の記録 (unity/ghosts) と回帰の場面 (unity/scenarios) の車の中心が壁を横切らず、壁から MIN_TRACK_CLEAR_M 以上離れている
     (0.5 m より長い 1 行の跳びは「コースの外に置いた車を出し入れする」書き方なので、線としては見ない)
  3. Unity の course.json の壁・参照線が、今の course.py・route.yaml と同じ (export_unity_course.py の書き忘れ)
作り直し方: docs/regulation.md の 9 章、参照線は tools/make_route_driven.sh と route_attack.yaml の頭の説明
"""
import ast
import csv
import glob
import json
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '../../../../..'))
sys.path.insert(0, HERE)
import course as C  # noqa: E402

CFG = os.path.join(REPO, 'jetson/ros_ws/src/minicar_planning/config')
# 使っている参照線: sim の既定 (planning.yaml / planning_attack.yaml の shortcut・outer と⑥矢印の左の分岐) と
# 実車の予選で使う外周 (tools/realcar_run の ROUTE:-outer_u と q.sh の outer_u2)
USED_ROUTES = {
    'route.yaml': ('shortcut', 'outer', 'shortcut_arrow_left', 'outer_u', 'outer_u2'),
    'route_attack.yaml': ('shortcut', 'outer', 'shortcut_arrow_left'),
}
REAL_ROUTES = ('outer_u', 'outer_u2')
MIN_ROUTE_CLEAR_M = 0.25      # make_route.py は 0.30 m を保証する。それより 5 cm 以上近ければ作り直し忘れ
MIN_TRACK_CLEAR_M = 0.15      # 記録・場面の車の中心 (車体の半幅 0.10 m + 余り)
JUMP_M = 0.5
# 作り直しを後回しにしているもの: {ファイル名: 理由}。ここに書いたものは失敗にせず警告にする
KNOWN_STALE = {}

W = np.asarray(C.WALLS_M, float)
WA, WB = W[:, :2], W[:, 2:]


def clearance(P):
    d = WB - WA
    L2 = np.maximum((d * d).sum(1), 1e-12)
    t = np.clip(((P[:, None, :] - WA[None]) * d[None]).sum(2) / L2[None], 0.0, 1.0)
    q = WA[None] + t[..., None] * d[None]
    r = np.linalg.norm(P[:, None, :] - q, axis=2)
    return r.min(1), r.argmin(1)


def crossings(P, closed=False):
    """線分 P[i]→P[i+1] が壁を横切る所 [(i, 壁の番号)]。JUMP_M より長い跳びは見ない"""
    Q = np.vstack([P, P[:1]]) if closed else P
    a, b = Q[:-1], Q[1:]
    keep = np.linalg.norm(b - a, axis=1) <= JUMP_M

    def ccw(p, q, r):
        return (r[..., 1] - p[..., 1]) * (q[..., 0] - p[..., 0]) - (q[..., 1] - p[..., 1]) * (r[..., 0] - p[..., 0])
    A, B = a[:, None, :], b[:, None, :]
    c1 = ccw(A, B, WA[None]) * ccw(A, B, WB[None]) < 0
    c2 = ccw(WA[None], WB[None], A) * ccw(WA[None], WB[None], B) < 0
    hit = c1 & c2 & keep[:, None]
    return [(int(i), int(j)) for i, j in zip(*np.nonzero(hit))]


def load_curvature_check():
    """route_guide.py の検査をそのまま使う (rclpy を読み込まずに、関数の定義だけ取り出す)"""
    path = os.path.join(CFG, '../scripts/route_guide.py')
    want = ('route_turn_curvature', 'check_route_curvature')
    body = [n for n in ast.parse(open(path).read()).body if isinstance(n, ast.FunctionDef) and n.name in want]
    ns = {'np': np}
    exec(compile(ast.Module(body, []), path, 'exec'), ns)
    return [ns[n] for n in want]


results = []   # (ok, 名前, 説明, 警告だけか)


def check(name, ok, msg, warn_only=False):
    results.append((ok, name, msg, warn_only))


def check_track(name, P, min_clear, closed, strict):
    if len(P) < 2:
        return
    c, wi = clearance(P)
    x = crossings(P, closed)
    i = int(np.argmin(c))
    msg = f'壁まで最小 {c[i]:.3f} m ({P[i, 0]:.2f}, {P[i, 1]:.2f}、壁 {wi[i]})'
    if x:
        k, j = x[0]
        msg += f'、壁を横切る {len(x)} 回 (最初は ({P[k, 0]:.2f}, {P[k, 1]:.2f}) で壁 {j} {W[j].round(3).tolist()})'
    ok = not x and (c.min() >= min_clear if strict else True)
    reason = KNOWN_STALE.get(name)
    if reason:
        msg += f' — 後回し: {reason}'
    check(name, ok, msg, warn_only=(not strict) or bool(reason))


# 1. 参照線
for path in sorted(glob.glob(os.path.join(CFG, 'route*.yaml'))):
    fn = os.path.basename(path)
    data = yaml.safe_load(open(path))
    used = USED_ROUTES.get(fn, ())
    for name in used:
        if name not in data:
            check(f'{fn}:{name}', False, '使っている参照線が無い')
    for name, v in data.items():
        if not (isinstance(v, dict) and 'waypoints' in v):
            continue
        P = np.asarray(v['waypoints'], float)[:, :2]
        check_track(f'{fn}:{name}', P, MIN_ROUTE_CLEAR_M, closed=True, strict=name in used)

turn_curvature, check_curvature = load_curvature_check()
lim = yaml.safe_load(open(os.path.join(CFG, 'vehicle_m05real.yaml')))['route_guide']['ros__parameters']
for name in REAL_ROUTES:
    wp = yaml.safe_load(open(os.path.join(CFG, 'route.yaml')))[name]['waypoints']
    why = check_curvature(wp, lim['max_route_curvature_1pm'], lim['route_curvature_window_m'])
    kl, kr = turn_curvature(wp, lim['route_curvature_window_m'])[:2]
    check(f'route.yaml:{name} の曲がり', why is None, why or f"左 {kl:.2f}・右 {kr:.2f} 1/m (上限 {lim['max_route_curvature_1pm']:.2f})")

# 2. 相手の記録・回帰の場面
for sub in ('unity/ghosts', 'unity/scenarios'):
    for path in sorted(glob.glob(os.path.join(REPO, sub, '*.csv'))):
        rows = [r for r in csv.DictReader(open(path)) if r.get('x')]
        if not rows:
            continue
        P = np.array([(float(r['x']), float(r['y'])) for r in rows])
        check_track(f'{sub}/{os.path.basename(path)}', P, MIN_TRACK_CLEAR_M, closed=False, strict=True)

# 3. Unity の course.json
cj = json.load(open(os.path.join(REPO, 'unity/MinicarSim/Assets/StreamingAssets/course.json')))
UW = np.array([[w['x0'], w['y0'], w['x1'], w['y1']] for w in cj['walls']], float)
same = UW.shape == W.shape and np.allclose(UW, W, atol=1e-6)
check('course.json の壁', same,
      f'{len(UW)} 枚、course.py と同じ' if same else
      f'course.py と違う (course.json {len(UW)} 枚 / course.py {len(W)} 枚) → export_unity_course.py で書き直す')
ref = yaml.safe_load(open(os.path.join(CFG, 'route.yaml')))['shortcut']['waypoints']
flat = [round(float(v), 3) for p in ref for v in p[:2]]
cref = [round(float(v), 3) for v in cj.get('reference_line', [])]
check('course.json の参照線', cref == flat,
      'route.yaml の shortcut と同じ' if cref == flat else 'route.yaml の shortcut と違う → export_unity_course.py で書き直す')

verbose = '-v' in sys.argv
fail = [r for r in results if not r[0] and not r[3]]
warn = [r for r in results if not r[0] and r[3]]
for ok, name, msg, w in results:
    if verbose or not ok:
        print(f"{'OK  ' if ok else ('警告' if w else 'NG  ')} {name}: {msg}")
n = len(results)
print(f'=== {n - len(fail)}/{n} 件成功 (警告 {len(warn)}) ===')
sys.exit(1 if fail else 0)
