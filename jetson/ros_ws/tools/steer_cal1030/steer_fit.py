"""10/29 の実機の録画 (LiDAR 当て直しの真値 npz) から、舵の指令 → 本当の曲率 (ヨーレート / 速さ) の表を出す。
速さは位置を 0.2 s の中央値で均して 0.5 s 窓で微分 (録画の v は当て直しの差分で外れ値がある)。
舵の指令は遅れ (むだ時間+一次遅れ) をずらして合わせる。"""
import sys, glob, numpy as np
from scipy.signal import medfilt, savgol_filter
D = '/home/jetson/ros_ws/scratchpad/realcar_run'
L = 0.210
def load(tag):
    z = np.load(f'{D}/truth_{tag}.npz'); t = z['t']; dt = float(np.median(np.diff(t)))
    xm, ym = medfilt(z['x'], 9), medfilt(z['y'], 9)
    v = np.hypot(savgol_filter(xm, 21, 2, deriv=1, delta=dt), savgol_filter(ym, 21, 2, deriv=1, delta=dt))
    return t, v, z['wz'], z['steer'], z['thr'], z['ax']
def shifted(t, s, lag):
    return np.interp(t - lag, t, s)
def samples(tags, lag, vmin=0.6, vmax=2.8):
    S = []; K = []; AY = []
    for tag in tags:
        t, v, wz, st, thr, ax = load(tag)
        s = shifted(t, st, lag)
        ds = np.abs(np.gradient(s, t))                 # 舵が落ち着いているところだけ
        ok = (v > vmin) & (v < vmax) & (ds < 1.5) & (np.abs(ax) < 6.0)
        S.append(s[ok]); K.append((wz / np.maximum(v, 1e-3))[ok]); AY.append((v * wz)[ok])
    return np.concatenate(S), np.concatenate(K), np.concatenate(AY)
if __name__ == '__main__':
    groups = {'中立1772': ['20261029_154045', '20261029_154609', '20261029_155404', '20261029_155844'],
              '中立1790': ['20261029_152854', '20261029_153241', '20261029_153609']}
    for name, tags in groups.items():
        best = None
        for lag in np.arange(0.0, 0.41, 0.02):
            s, k, _ = samples(tags, lag)
            c = np.corrcoef(s, k)[0, 1]
            if best is None or c > best[1]: best = (lag, c)
        lag = best[0]; s, k, ay = samples(tags, lag)
        print(f'== {name} ({len(tags)} 本) 遅れ {lag:.2f} s (相関 {best[1]:.3f})  点数 {len(s)}')
        print('  指令    点数  曲率(中央) 25%   75%   |ay|中央  モデル tan(cmd/3.4)/L')
        for lo in np.arange(-1.0, 1.0, 0.1):
            m = (s >= lo) & (s < lo + 0.1)
            if m.sum() < 15: continue
            c = lo + 0.05
            print(f'  {c:+.2f}  {m.sum():5d}  {np.median(k[m]):+6.2f}  {np.percentile(k[m],25):+6.2f} {np.percentile(k[m],75):+6.2f}  {np.median(np.abs(ay[m])):5.2f}   {np.tan(c/3.4)/L:+6.2f}')
        for side, mm in (('左', (s > 0.1) & (s < 0.7)), ('右', (s < -0.1) & (s > -0.7))):
            A = np.vstack([s[mm], np.ones(mm.sum())]).T
            g, off = np.linalg.lstsq(A, k[mm], rcond=None)[0]
            print(f'  {side} 0.1〜0.7 の傾き {g:.2f} 1/m (切片 {off:+.3f})')
        m0 = np.abs(s) < 0.05
        print(f'  指令 0 付近の曲率 {np.median(k[m0]):+.3f} 1/m ({m0.sum()} 点)')
