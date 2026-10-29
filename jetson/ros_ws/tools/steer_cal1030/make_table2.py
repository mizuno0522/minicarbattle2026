"""10/29 の 7 本 (中立 1772 の 4 本 + 1790 の 3 本、1790 は指令を +0.06 ずらして中立をそろえる) から舵の表を作り、組ごとの外れを比べる"""
import numpy as np, sys
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/steer_cal1030')
from steer_fit import samples
G = {'1772': (['20261029_154045', '20261029_154609', '20261029_155404', '20261029_155844'], 0.0),
     '1790': (['20261029_152854', '20261029_153241', '20261029_153609'], 0.06)}
data = {n: samples(t, 0.12) for n, (t, _) in G.items()}
S = np.concatenate([np.clip(data[n][0] + G[n][1], -1, 1) for n in G]); K = np.concatenate([data[n][1] for n in G])
grid = np.round(np.arange(0.1, 1.01, 0.1), 2)
def side(sign):
    out = []
    for c in grid:
        m = (sign * S > c - 0.07) & (sign * S <= c + 0.07)
        out.append(np.median(sign * K[m]) if m.sum() >= 40 else np.nan)
    return np.array(out)
kl, kr = side(1), side(-1)
print('左', np.round(kl, 2)); print('右', np.round(kr, 2))
kr = np.where(np.isnan(kr), kl, kr); kl = np.where(np.isnan(kl), kr, kl)
kl = np.maximum.accumulate(kl); kr = np.maximum.accumulate(kr)
cmd = np.concatenate([-grid[::-1], [0.0], grid]); kap = np.concatenate([-kr[::-1], [0.0], kl])
print('cmd  ', '[' + ', '.join(f'{x:.2f}' for x in cmd) + ']'); print('kappa', '[' + ', '.join(f'{x:.2f}' for x in kap) + ']')
for n in G:
    s = np.clip(data[n][0] + G[n][1], -1, 1); k = data[n][1]
    for lab, pr in (('表', np.interp(s, cmd, kap)), ('比例', np.tan(s / 3.4) / 0.21)):
        e = np.abs(k - pr); m = np.abs(s) > 0.2; m2 = np.abs(s) > 0.75
        print(f'  {n} {lab}: 全体 {np.median(e):.3f}  |指令|>0.2 {np.median(e[m]):.3f}  |指令|>0.75 {np.median(e[m2]):.3f}  (偏り>0.75 {np.median((k-pr)[m2]*np.sign(s[m2])):+.3f})')
