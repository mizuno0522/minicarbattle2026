#!/usr/bin/env python3
"""単体ハーネス (tools/mppi_isolated.py) で MPPI パラメータを掃引する。
指標: cte p95 / jitter (Δδ RMS) / head p95 / v_mean / laps (=速さの代理) / lost。
"""
import sys, os, json, time, statistics
sys.path.insert(0, '/home/jetson/ros_ws/tools')
import mppi_isolated as H

STEPS = int(os.environ.get('STEPS', 1500))
SEEDS = list(range(int(os.environ.get('SEEDS', 3))))

class EmaFollower(H.MppiFollower):
    """出力側の一次平滑 (H9): steer_out = a*prev + (1-a)*steer"""
    name = 'mppi'
    def __init__(self, seed=0, params=None, alpha=0.5):
        super().__init__(seed=seed, params=params)
        self.alpha = alpha; self.prev = None
    def _finish(self, res):
        s, v = super()._finish(res)
        if self.prev is None: self.prev = s
        s = self.alpha * self.prev + (1 - self.alpha) * s
        self.prev = s
        return s, v

def cfgs2():
    C = []
    C.append(('H6 n_steps=20', {'n_steps': 20}))
    C.append(('H6 arc_step=0.13', {'arc_step_m': 0.13}))
    for v in (10.0, 50.0):                   C.append((f'H7 w_head={v}', {'w_head': v}))
    C.append(('H8 K=128', {'n_samples': 128}))
    C.append(('H8 K=64', {'n_samples': 64}))
    for v in (0.3, 0.5):                     C.append((f'H9 ema alpha={v}', {'__ema': v}))
    for v in (0.10, 0.25):                   C.append((f'H10 sigma_speed={v}', {'sigma_speed': v}))
    C.append(('M3 warm_shift=arc', {'warm_shift': 'arc'}))
    C.append(('H11 lambda_temp=1.0', {'lambda_temp': 1.0}))
    C.append(('H3 smooth_window=7', {'smooth_window': 7}))
    C.append(('C1 sig.08+lp2', {'sigma_steer': 0.08, 'lp_cutoff_hz': 2.0}))
    C.append(('C2 sig.08+neff.25', {'sigma_steer': 0.08, 'neff_target_frac': 0.25}))
    C.append(('C3 sig.08+lp2+neff.25', {'sigma_steer': 0.08, 'lp_cutoff_hz': 2.0, 'neff_target_frac': 0.25}))
    C.append(('C4 C3+wds88', {'sigma_steer': 0.08, 'lp_cutoff_hz': 2.0, 'neff_target_frac': 0.25, 'w_dsteer': 88.0}))
    C.append(('C5 lp2+neff.25', {'lp_cutoff_hz': 2.0, 'neff_target_frac': 0.25}))
    C.append(('C6 C3+arc', {'sigma_steer': 0.08, 'lp_cutoff_hz': 2.0, 'neff_target_frac': 0.25, 'warm_shift': 'arc'}))
    C.append(('C7 C3+ema.3', {'sigma_steer': 0.08, 'lp_cutoff_hz': 2.0, 'neff_target_frac': 0.25, '__ema': 0.3}))
    return C

def cfgs3():
    A = {'arc_step_m': 0.13}; W = {'w_head': 10.0}
    C = []
    C.append(('D1 arc.13+wh10', {**A, **W}))
    C.append(('D2 N20+wh10', {'n_steps': 20, **W}))
    C.append(('D3 D1+lp2', {**A, **W, 'lp_cutoff_hz': 2.0}))
    C.append(('D4 D1+neff.25', {**A, **W, 'neff_target_frac': 0.25}))
    C.append(('D5 D1+sig.08', {**A, **W, 'sigma_steer': 0.08}))
    C.append(('D6 D3+neff.25', {**A, **W, 'lp_cutoff_hz': 2.0, 'neff_target_frac': 0.25}))
    C.append(('D7 N20+wh10+lp2', {'n_steps': 20, **W, 'lp_cutoff_hz': 2.0}))
    C.append(('D8 D3+sig.08', {**A, **W, 'lp_cutoff_hz': 2.0, 'sigma_steer': 0.08}))
    C.append(('T1 w_head=5', {'w_head': 5.0}))
    C.append(('T2 arc.15', {'arc_step_m': 0.15}))
    C.append(('T3 N25', {'n_steps': 25}))
    C.append(('T4 arc.13+wh5', {**A, 'w_head': 5.0}))
    return C

def cfgs():
    if os.environ.get('SET') == '3':
        return cfgs3()
    if os.environ.get('SET') == '2':
        return cfgs2()
    C = []
    C.append(('base', {}))
    for v in (0.06, 0.08, 0.13):            C.append((f'H1 sigma_steer={v}', {'sigma_steer': v}))
    for v in (22.0, 88.0, 150.0):           C.append((f'H2 w_dsteer={v}', {'w_dsteer': v}))
    for v in (3, 9):                         C.append((f'H3 smooth_window={v}', {'smooth_window': v}))
    for v in (2.0, 8.0):                     C.append((f'H3 lp_cutoff_hz={v}', {'lp_cutoff_hz': v}))
    for v in (0.10, 0.25, 0.35):             C.append((f'H4 neff_target_frac={v}', {'neff_target_frac': v}))
    for v in (0.0, 3.0):                     C.append((f'H5 w_steer={v}', {'w_steer': v}))
    C.append(('H6 n_steps=20', {'n_steps': 20}))
    C.append(('H6 arc_step=0.13', {'arc_step_m': 0.13}))
    for v in (10.0, 50.0):                   C.append((f'H7 w_head={v}', {'w_head': v}))
    C.append(('H8 K=128', {'n_samples': 128}))
    C.append(('H8 K=64', {'n_samples': 64}))
    for v in (0.3, 0.5):                     C.append((f'H9 ema alpha={v}', {'__ema': v}))
    for v in (0.10, 0.25):                   C.append((f'H10 sigma_speed={v}', {'sigma_speed': v}))
    return C

def run(label, p, track):
    ema = p.pop('__ema', None)
    if ema is not None:
        ctor = lambda sd: EmaFollower(seed=sd, params=p, alpha=ema)
    else:
        ctor = lambda sd: H.MppiFollower(seed=sd, params=p)
    t0 = time.time()
    N = int(p.get('n_steps', 15)); step = float(p.get('arc_step_m', 0.10))
    prof = H.SpeedProfile(track)
    vfn = lambda s: prof.horizon(s, N, step)
    med, runs = H.median_of_seeds(ctor, track, SEEDS, steps=STEPS, v_target_fn=vfn)
    med['label'] = label; med['params'] = p if ema is None else dict(p, ema=ema)
    med['wall_s'] = round(time.time() - t0, 1)
    med['lost_n'] = sum(r['lost'] for r in runs)
    return med

if __name__ == '__main__':
    track = H.Track('shortcut', half_width=0.30)
    only = sys.argv[1:]  # ラベル前方一致で絞る
    out = os.environ.get('OUT', '/home/jetson/ros_ws/scratchpad/sweep/results.jsonl')
    for label, p in cfgs():
        if only and not any(label.startswith(o) for o in only):
            continue
        r = run(label, dict(p), track)
        print(f"{label:28s} cte95={r['cte_p95']:.3f} jit={r['jitter']:.4f} "
              f"head95={r['head_p95']:.3f} v={r['v_mean']:.2f} laps={r['laps']:.3f} "
              f"neff={r.get('n_eff_med', 0):.0f} solve95={r['solve_ms_p95']:.1f}ms "
              f"lost={r['lost_n']} ({r['wall_s']}s)", flush=True)
        with open(out, 'a') as f:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
