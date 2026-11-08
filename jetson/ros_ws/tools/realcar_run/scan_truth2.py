#!/usr/bin/env python3
"""録画の LiDAR を地図の壁に当て直して、車輪速に頼らない位置・速度を出す (閉じた bag を渡す)。
usage: scan_truth.py <bag> [--out truth.npz] [--step 6]
車輪速センサが無い実機では /fusion/odom の速度はスロットルからの見積もりに引かれる。ここでは 1 スキャンごとに
点と壁の線分の距離を最小にする姿勢 (x, y, yaw) を解き、位置の時間変化から速度を出す。初期値は前のスキャンの解を
ジャイロと前の速度で進めたもの、当たりが悪いときだけ /fusion/odom に戻す。
出力 npz: t, x, y, yaw, v (進行方向の速度、0.25 s 窓の当てはめ), inl (壁に乗った点の割合), rms, thr, steer, wz, ax, v_fus"""
import sqlite3, glob, sys, os, math, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
from course import default_course


def nearest(P, W):
    """点 P (n,2) から壁 W (m,4) への最近点の距離 (符号つき法線方向) と法線。"""
    a = W[:, :2]; d = W[:, 2:] - a; L2 = np.maximum(1e-9, (d ** 2).sum(1))
    u = np.clip(((P[:, None, :] - a[None]) * d[None]).sum(2) / L2[None], 0.0, 1.0)
    q = a[None] + u[..., None] * d[None]; e = P[:, None, :] - q; dist = np.hypot(e[..., 0], e[..., 1])
    j = dist.argmin(1); i = np.arange(len(P)); dm = dist[i, j]
    n = e[i, j] / np.maximum(dm, 1e-6)[:, None]
    return dm, n


def icp(pts, W, x, y, th, iters=8):
    global NALONG
    gate = 0.9      # 広く始めて絞る (通路では前後が決まりにくく、狭い門だと正面の壁を外したまま滑る)
    for k in range(iters):
        c, s = math.cos(th), math.sin(th)
        P = np.stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]], 1)
        dm, n = nearest(P, W)
        m = dm < gate
        if m.sum() < 25:
            NALONG = 0; return x, y, th, 0.0, 9.9
        # 残差 r = n・(P - q) = dm。姿勢の微小変化 (dx, dy, dth) に対する変化: n・(dx, dy) + n・(dP/dth) dth
        dPth = np.stack([-(P[m, 1] - y), (P[m, 0] - x)], 1)
        J = np.column_stack([n[m, 0], n[m, 1], (n[m] * dPth).sum(1)])
        r = dm[m]; w = 1.0 / np.maximum(1.0, r / 0.05)         # Huber
        A = J * w[:, None]
        try: dlt = np.linalg.solve(A.T @ J + np.diag([1e-3, 1e-3, 1e-2]), -A.T @ r)
        except np.linalg.LinAlgError: break
        x += float(dlt[0]); y += float(dlt[1]); th += float(dlt[2])
        gate = max(0.12, gate * 0.65)
    c, s = math.cos(th), math.sin(th)
    P = np.stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]], 1)
    dm, n = nearest(P, W); m = dm < 0.10
    NALONG = int((m & (np.abs(n[:, 0] * c + n[:, 1] * s) > 0.7)).sum())   # 前後を決める点 (正面・背後の壁)
    return x, y, th, float(m.mean()), float(np.sqrt((dm[m] ** 2).mean())) if m.any() else 9.9


def robust_speed(T, X, Y, TH, INL, knot=0.15):
    """位置の時間変化から進行方向の速度。x(t), y(t) を 3 次のスプライン (節 knot 秒) に当て、解の飛びは重みを下げて
    当て直す (Huber)。走行のまとまり (0.5 s 以上の切れ目で分ける) ごと。戻り値は速度と、平滑化した x, y。"""
    from scipy.interpolate import LSQUnivariateSpline
    V = np.full(len(T), np.nan); XS = X.copy(); YS = Y.copy()
    cut = np.where(np.diff(T) > 0.5)[0] + 1
    for seg in np.split(np.arange(len(T)), cut):
        if len(seg) < 40: continue
        t = T[seg] - T[seg[0]]; w0 = np.where(INL[seg] >= 0.5, 1.0, 0.2); w = w0.copy(); sx = None
        # 粗い節から始めて外れを落とし、細かくする (最初から細かいと 3 点続く飛びにスプラインが付いていく)
        for kk, rej in ((0.40, 0.15), (0.40, 0.12), (0.25, 0.10), (0.25, 0.08), (knot, 0.06), (knot, 0.06)):
            kn = np.arange(kk, t[-1] - kk / 2, kk)
            try: sx = LSQUnivariateSpline(t, X[seg], kn, w=w, k=3); sy = LSQUnivariateSpline(t, Y[seg], kn, w=w, k=3)
            except Exception: sx = None; break
            r = np.hypot(X[seg] - sx(t), Y[seg] - sy(t)); w = np.where(r > rej, 1e-3, w0 / np.maximum(1.0, r / 0.03))
        if sx is None: continue
        vx, vy = sx.derivative()(t), sy.derivative()(t)
        V[seg] = vx * np.cos(TH[seg]) + vy * np.sin(TH[seg]); XS[seg] = sx(t); YS[seg] = sy(t)
    return V, XS, YS


NALONG = 0
NOFUS = '--nofus' in sys.argv

def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    def opt(k, d): return sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
    out = opt('--out', None); step = int(opt('--step', 6))
    for o in (out, str(step), '--nofus'):
        if o in args: args.remove(o)
    B = args[0].rstrip('/')
    out = out or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'truth_' + os.path.basename(B) + '.npz')
    W = np.asarray(default_course(use_shortcut=False, narrow_divider=True).wall_segments(), float)
    db = sqlite3.connect('file:' + sorted(glob.glob(B + '/*.db3'))[-1] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
    o = rd('/fusion/odom', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w), m.twist.twist.linear.x))
    a = rd('/actuator_cmd', DriveCommand, lambda m: (m.throttle_norm, m.steer_norm)); wz = rd('/imu/yaw_rate', Float32, lambda m: (m.data,))
    im = rd('/imu/data_raw', Imu, lambda m: (m.linear_acceleration.x,))
    oyaw = np.unwrap(o[:, 3])
    mvt = o[np.abs(o[:, 4]) > 0.05, 0]
    def run_at(t):
        i = np.searchsorted(mvt, t); return (i < len(mvt) and mvt[i] - t < 1.0) or (i > 0 and t - mvt[i - 1] < 1.0)
    T, X, Y, TH, INL, RMS, NA = [], [], [], [], [], [], []
    x = y = th = None; vprev = 0.0; tprev = None; bad = 0
    ang = None
    for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
        m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t < o[0, 0] or t > o[-1, 0]: continue
        if not run_at(t): continue          # 待機中は飛ばす (録画の 8 割以上)
        if ang is None: ang = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
        r = np.asarray(m.ranges, np.float32)[::step]; aa = ang[::step]
        k = np.isfinite(r) & (r > 0.25) & (r < 9.0)
        if k.sum() < 40: continue
        pts = np.stack([r[k] * np.cos(aa[k]), r[k] * np.sin(aa[k])], 1).astype(float)
        fx, fy, fth = np.interp(t, o[:, 0], o[:, 1]), np.interp(t, o[:, 0], o[:, 2]), np.interp(t, o[:, 0], oyaw)
        if x is None or bad >= 4: x0, y0, th0 = fx, fy, fth
        else:
            dt = t - tprev; w = float(np.interp(t - dt / 2, wz[:, 0], wz[:, 1]))
            th0 = th + w * dt; x0 = x + vprev * dt * math.cos(th0); y0 = y + vprev * dt * math.sin(th0)
        nx, ny, nth, inl, rms = icp(pts, W, x0, y0, th0)
        # 融合の姿勢からも解いて、壁に乗る点が多いほうを採る (前の解の持ち越しで滑り続けないように)
        na = NALONG
        if NOFUS and inl < 0.45:      # 見失ったときだけ融合から解き直す
            cx, cy, cth, cinl, crms = icp(pts, W, fx, fy, fth)
            if cinl > inl + 0.02: nx, ny, nth, inl, rms = cx, cy, cth, cinl, crms; na = NALONG
        elif not NOFUS:
            cx, cy, cth, cinl, crms = icp(pts, W, fx, fy, fth)
            if cinl > inl + 0.02: nx, ny, nth, inl, rms = cx, cy, cth, cinl, crms; na = NALONG
        NA.append(na)
        bad = bad + 1 if inl < 0.45 else 0
        if tprev is not None and inl >= 0.45 and x is not None and 0.005 < t - tprev < 0.2:
            vi = ((nx - x) * math.cos(nth) + (ny - y) * math.sin(nth)) / (t - tprev)
            if abs(vi) < 6.0: vprev = 0.6 * vprev + 0.4 * vi
        x, y, th, tprev = nx, ny, nth, t
        T.append(t); X.append(x); Y.append(y); TH.append(th); INL.append(inl); RMS.append(rms)
    T = np.array(T); X = np.array(X); Y = np.array(Y); TH = np.unwrap(np.array(TH)); INL = np.array(INL); RMS = np.array(RMS)
    V, XS, YS = robust_speed(T, X, Y, TH, INL); good = INL >= 0.5
    ax0 = np.interp(T, im[:, 0], im[:, 1])
    np.savez(out, nalong=np.array(NA), t=T, x=X, y=Y, xs=XS, ys=YS, yaw=TH, v=V, inl=INL, rms=RMS, thr=np.interp(T, a[:, 0], a[:, 1]), steer=np.interp(T, a[:, 0], a[:, 2]),
             wz=np.interp(T, wz[:, 0], wz[:, 1]), ax=ax0, v_fus=np.interp(T, o[:, 0], o[:, 4]), x_fus=np.interp(T, o[:, 0], o[:, 1]), y_fus=np.interp(T, o[:, 0], o[:, 2]))
    ok = np.isfinite(V)
    print(f'{os.path.basename(B)}: スキャン {len(T)}、当たり >= 0.5 が {good.mean() * 100:.0f}%、rms 中央 {np.median(RMS[good]) * 100:.1f} cm、速度が出た {ok.mean() * 100:.0f}%')
    mv = ok & (np.abs(V) > 0.5)
    if mv.sum() > 50:
        d = np.interp(T[mv], o[:, 0], o[:, 4]) - V[mv]
        print(f'  融合の速度 - LiDAR の速度: 中央 {np.median(d):+.2f}、5〜95% {np.percentile(d, 5):+.2f}〜{np.percentile(d, 95):+.2f} m/s  → {out}')


if __name__ == '__main__':
    main()
