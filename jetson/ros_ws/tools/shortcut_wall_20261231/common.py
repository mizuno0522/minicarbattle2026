"""近道の壁の分析で共通に使うもの: 場所、線、壁とのすき間、1 本走らせる関数。"""
import json
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
SIM = os.path.join(HERE, '..', 'sim_noros')
ROUTE = os.path.realpath(os.path.join(HERE, '..', '..', 'src', 'minicar_planning', 'config', 'route.yaml'))
OUT = os.environ.get('SHORTCUT_WALL_OUT', '/tmp/shortcut_wall')     # 走らせた結果の置き場 (リポジトリの外)
sys.path.insert(0, SIM)
from eval import CAR, LINE, LS  # noqa: E402

TRACE = 't x y yaw v vy r steer cmd ex ey eyaw sest vcmd vest gap gr gf hits lap alat'.split()   # run.py --trace の列
OPENING = (6.3, 2.9)                       # 近道の開口 (この点から線に沿って測る)
WALLS = np.load(os.path.join(HERE, 'walls.npy'))      # 壁の線分 x0 y0 x1 y1 (sim のコース)


def read_line(name):
    """線の点の列。lines.yaml、無ければ route.yaml から"""
    for p in (os.path.join(HERE, 'lines.yaml'), ROUTE):
        t = '\n' + open(p).read()
        if f'\n{name}:' in t:
            b = re.split(r'\n[a-z]\w*:', t[t.index(f'\n{name}:') + 1:])[0]
            return np.array(re.findall(r'- \[([-\d.]+), ([-\d.]+)\]', b), float)
    raise SystemExit(f'線が無い: {name}')


class Line:
    """線に沿った距離と横ずれ (左が正) を出す"""

    def __init__(self, name):
        self.R = read_line(name)
        seg = np.diff(np.vstack([self.R, self.R[:1]]), axis=0)
        self.s = np.r_[0, np.cumsum(np.hypot(*seg.T))]
        self.psi = np.unwrap(np.arctan2(seg[:, 1], seg[:, 0]))
        self.kappa = np.gradient(self.psi, self.s[:-1])
        self.s_open = self.proj(*OPENING)[0]

    def proj(self, x, y):
        k = int(np.argmin((x - self.R[:, 0]) ** 2 + (y - self.R[:, 1]) ** 2))
        th, dx, dy = self.psi[k], x - self.R[k, 0], y - self.R[k, 1]
        return self.s[k] + dx * np.cos(th) + dy * np.sin(th), -dx * np.sin(th) + dy * np.cos(th), th


def wall_gap(x, y, yaw):
    """車体 (半径 9.5 cm の円 3 つ。後ろ車軸から -5・13・30 cm) と壁のすき間 [cm]。戻り値: 円ごとの値 (3, n)"""
    W, g = WALLS, []
    dx, dy = W[:, 2] - W[:, 0], W[:, 3] - W[:, 1]
    for o in (-.05, .13, .30):
        px, py = (np.atleast_1d(x) + o * np.cos(yaw))[:, None], (np.atleast_1d(y) + o * np.sin(yaw))[:, None]
        t = np.clip(((px - W[:, 0]) * dx + (py - W[:, 1]) * dy) / np.maximum(1e-12, dx * dx + dy * dy), 0, 1)
        g.append(np.hypot(px - W[:, 0] - t * dx, py - W[:, 1] - t * dy).min(1) - .095)
    return np.array(g) * 100


def at_exit(x, y):
    """近道の出口 (触れていた所) の中か"""
    return (x > 6.6) & (x < 8.4) & (y > 3.4) & (y < 4.8)


def route_file():
    """今の route.yaml に候補の線を足したもの。sim.launch.py の route_file:= に渡す"""
    os.makedirs(OUT, exist_ok=True)
    p = os.path.join(OUT, 'route_with_candidates.yaml')
    open(p, 'w').write(open(ROUTE).read().rstrip('\n') + '\n' + open(os.path.join(HERE, 'lines.yaml')).read())
    return p


def run(line, seed, args=(), env=None, trace=None, route='', course='near', ghost=None, limit=None):
    """ROS なしの sim で 1 本。line は線の名前、course は near (近道) / outer (外周)。戻り値は run.py の RESULT"""
    a = {**dict(x.split(':=', 1) for x in [*CAR, 'mode:=qualify', *LINE[course], 'v_max:=3.0', *LS]), 'route_name': line}
    if route:
        a['route_file'] = route
    opt, rest = [], list(args)
    while '--set' in rest:
        i = rest.index('--set')
        opt += rest[i:i + 2]
        del rest[i:i + 2]
    a.update(x.split(':=', 1) for x in rest)
    for k, v in (('--trace', trace), ('--ghost', ghost), ('--time', limit)):
        if v:
            opt += [k, str(v)]
    r = subprocess.run([sys.executable, os.path.join(SIM, 'run.py'), '--seed', str(seed), *opt, *[f'{k}:={v}' for k, v in a.items()]],
                       capture_output=True, text=True, env={**os.environ, **(env or {})})
    q = [x for x in r.stdout.splitlines() if x.startswith('RESULT ')]
    return json.loads(q[0][7:]) if q else dict(err=(r.stderr.strip().splitlines() or ['?'])[-1])


def summarize(a):
    """run.py --trace の 1 本 → 出口のすき間 (周ごと) と、それ以外で一番狭い所"""
    a = a[a[:, 0] > 4]
    ex, lap, gap = at_exit(a[:, 1], a[:, 2]), a[:, TRACE.index('lap')], a[:, TRACE.index('gap')] * 100
    e = [round(float(gap[ex & (lap == k)].min()), 1) if (ex & (lap == k)).any() else None for k in range(3)]
    o = np.nonzero(~ex)[0]
    j = o[np.argmin(gap[o])]
    return dict(exit_cm=e, other_cm=round(float(gap[j]), 1), other_at=[round(float(a[j, 1]), 1), round(float(a[j, 2]), 1)], hits=int(a[-1, TRACE.index('hits')]))
