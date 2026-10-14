#!/usr/bin/env python3
"""予選の外周の線 (route.yaml の outer_u など) を laptime_line_opt と同じ方法で最適化する (10/14)。
左右で違う曲率の上限 (左 半径 1.0 m・右 1.15 m)、図面に無い壁 5 か所 (fusion.yaml の match_extra_walls) も避ける。
  python3 line_opt_outer.py --name outer_u --out route_x.yaml [--ay 4.5 --vmax 3.0 --aacc 2.0 --adec 2.0]
出力は route.yaml の写しで、shortcut キーに結果を入れる (sp.analyze がそれを読む)。"""
import argparse, os, sys, tempfile
import numpy as np, yaml
sys.path.insert(0, '/home/jetson/ros_ws/tools')
import laptime_line_opt as lo, min_curvature_qp as q, speed_profile as sp, course  # noqa
import make_route as mr  # noqa

ROUTE = '/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'
FUS = '/home/jetson/ros_ws/src/minicar_fusion/config/fusion.yaml'

ap = argparse.ArgumentParser()
ap.add_argument('--name', default='outer_u'); ap.add_argument('--out', required=True)
ap.add_argument('--ay', type=float, default=4.5); ap.add_argument('--vmax', type=float, default=3.0)
ap.add_argument('--aacc', type=float, default=2.0); ap.add_argument('--adec', type=float, default=2.0)
ap.add_argument('--kl', type=float, default=1.0); ap.add_argument('--kr', type=float, default=1 / 1.15)
ap.add_argument('--pen', type=float, default=200.0, help='曲率の上限を超えた分の罰 [s/(1/m)²/m]')
ap.add_argument('--knots', type=int, default=64); ap.add_argument('--maxiter', type=int, default=200)
ap.add_argument('--restarts', type=int, default=2); ap.add_argument('--keep', type=float, nargs=4, action='append', default=[],
                help='この箱 (x0 y0 x1 y1) の中は元の線のまま')
a = ap.parse_args()

d = yaml.safe_load(open(ROUTE))
tmp = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
d2 = dict(d); d2['shortcut'] = d[a.name]; yaml.safe_dump(d2, tmp, default_flow_style=None, sort_keys=False); tmp.close()

def _find(o):
    if isinstance(o, dict):
        for k, v in o.items():
            if k == 'match_extra_walls':
                return v
            r = _find(v)
            if r is not None:
                return r
ew = np.asarray(_find(yaml.safe_load(open(FUS))), dtype=float).reshape(-1, 4)
_orig_build = q.build_obstacles
def build2():
    s, c = _orig_build()
    return np.vstack([s, ew]), np.concatenate([c, np.full(len(ew), q.CLEAR_WALL)])
q.build_obstacles = build2


class P2(lo.Problem):
    def lap(self, theta):
        self.n_eval += 1
        qpts, _ = self.line(theta)
        pts, s, L = sp.resample_closed(qpts, self.ds)
        k = sp.curvature(pts, self.ds, self.window)
        f = np.interp(np.linspace(0, 1, len(pts), endpoint=False), np.linspace(0, 1, self.N, endpoint=False), self.f)
        v_lim = np.minimum(self.v_max, np.sqrt(self.ay / np.maximum(np.abs(k), 1e-6))) * f
        over = np.maximum(0.0, k - a.kl) + np.maximum(0.0, -k - a.kr)
        v = sp.forward_backward(v_lim, self.ds, self.a_acc, self.a_dec)
        self.last_over = float(over.max())
        return sp.lap_time(v, self.ds) + a.pen * float(np.sum(over ** 2) * self.ds)


params = yaml.safe_load(open(sp.PLANNING_YAML))['mppi_controller']['ros__parameters']
base = sp.load_route(tmp.name)
P = P2(base, 0.10, params, a.aacc, a.adec, a.ay, a.vmax, a.knots, 0.30)
for x0, y0, x1, y1 in a.keep:
    m = (P.pts[:, 0] >= x0) & (P.pts[:, 0] <= x1) & (P.pts[:, 1] >= y0) & (P.pts[:, 1] <= y1)
    P.lo[m] = np.maximum(P.lo[m], -0.02); P.hi[m] = np.minimum(P.hi[m], 0.02)
k0 = sp.curvature(P.pts, 0.10, 0.30)
print(f'{a.name}: {P.L:.2f} m 推定 {P.lap(np.zeros(a.knots)):.3f} s  曲率 左max {k0.max():.2f} 右max {-k0.min():.2f}  回転 {np.sum(k0) * 0.1 / 2 / np.pi:+.2f} 周')
from scipy.optimize import minimize
rng = np.random.default_rng(0); best = (P.lap(np.zeros(a.knots)), np.zeros(a.knots))
for r in range(a.restarts):
    x0 = np.zeros(a.knots) if r == 0 else best[1] + rng.uniform(-0.2, 0.2, a.knots)
    res = minimize(P.lap, x0, method='Powell', bounds=[(-1.2, 1.2)] * a.knots, options=dict(maxiter=a.maxiter, xtol=1e-3, ftol=1e-5))
    print(f'  試行 {r + 1}: {res.fun:.3f} s')
    if res.fun < best[0]:
        best = (res.fun, res.x.copy())
qpts, alpha = P.line(best[1])
fin = mr.smooth(mr.resample([tuple(p) for p in qpts], 0.06), iters=6, w=0.2)
fin, npush, _ = mr.push_off_walls(fin, min_clear=mr.MIN_ROUTE_CLEAR)
fin = np.asarray(mr.resample(fin, 0.06))
pts, s, L = sp.resample_closed(fin, 0.10)
k = sp.curvature(pts, 0.10, 0.30)
def segdist(p, w):
    a0, b0 = w[:2], w[2:]; t = np.clip(np.dot(p - a0, b0 - a0) / np.dot(b0 - a0, b0 - a0), 0, 1); return np.hypot(*(p - a0 - t * (b0 - a0)))
dex = min(segdist(p, w) for p in fin for w in ew)
print(f'図面に無い壁 5 か所までの最小 {dex:.3f} m')
print(f'結果 {best[0]:.3f} s  全長 {L:.2f} m  曲率 左max {k.max():.2f} (上限 {a.kl:.2f}) 右max {-k.min():.2f} (上限 {a.kr:.2f})  '
      f'壁余裕 {mr.min_wall_clearance([tuple(p) for p in fin]):.3f} m  押し戻し {npush}  板の上 {q.on_plate_frac(fin) * 100:.1f}%')
seg = np.hypot(*(np.diff(np.vstack([fin, fin[:1]]), axis=0)).T)
out = {'waypoints': [[round(float(x), 3), round(float(y), 3)] for x, y in fin], 'total_length_m': round(float(seg.sum()), 3)}
yaml.safe_dump({'route': out}, open(a.out, 'w'), default_flow_style=None, sort_keys=False)
np.save(a.out.replace('.yaml', '_alpha.npy'), alpha)
