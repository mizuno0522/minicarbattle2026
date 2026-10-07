#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""較正の計算部分 (ROS 非依存。test_calib_math.py で合成データを使って確かめる)。

地磁気の較正モデルは mpu9250_node と同じ:
    corrected = S @ (raw - offset)          raw・offset は [T] (/imu/mag_raw の軸)
/imu/mag_raw は mpu9250_node が mag_axis_remap で AK8963 の軸を imu_link にそろえた後の値 (2026-10-07 から)。
ここでは計算を [uT] で行い、書き出すときに T へ直す。
S は「楕円体 → 球」の行列に、追加の軸の並べ替え P (そろえ方が合っていないとき用。通常は単位行列) と
水平出しを掛けたもの。
大きさは元の磁場の強さを保つ (単位球にしない)。sensor_fusion は |B_水平| を mag_nominal_ut と比べて
擾乱を弾くので、単位を変えると全部弾かれてしまう。
"""

import math

import numpy as np

# MPU-9250 データシート: 地磁気 (AK8963) の軸は加速度・ジャイロに対して X と Y が入れ替わり Z が逆。
#   imu = P_AK @ ak   (mpu9250_node の mag_axis_remap='ak8963' と同じ並べ替え)
P_AK8963 = np.array([[0.0, 1.0, 0.0],
                     [1.0, 0.0, 0.0],
                     [0.0, 0.0, -1.0]])
P_IDENT = np.eye(3)


def wrap_pi(a):
    return np.arctan2(np.sin(a), np.cos(a))


def circ_mean(a):
    a = np.asarray(a, float)
    return float(math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a))))


def circ_std(a):
    a = np.asarray(a, float)
    r = math.hypot(np.mean(np.sin(a)), np.mean(np.cos(a)))
    return float(math.sqrt(max(0.0, -2.0 * math.log(max(r, 1e-12)))))


def _sqrtm_spd(M):
    w, V = np.linalg.eigh(M)
    if np.any(w <= 0):
        raise ValueError("正定値でない (楕円体にならない)")
    return (V * np.sqrt(w)) @ V.T


# ---------------------------------------------------------------------
# 楕円体・楕円・球・円のフィット
# ---------------------------------------------------------------------
def fit_ellipsoid(X):
    """3D 楕円体 (一般の 2 次曲面 9 係数) を最小二乗で当てる。

    戻り値 (center[3], W[3x3], R):  W @ (x - center) が半径 R の球に乗る (R = 元の平均的な半径、
    W は対称で det=1 = 体積を変えない)。
    """
    X = np.asarray(X, float)
    x, y, z = X[:, 0], X[:, 1], X[:, 2]
    D = np.stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z], axis=1)
    # 数値の条件を良くするため平均と大きさで正規化してから解く
    v, *_ = np.linalg.lstsq(D, np.ones(len(X)), rcond=None)
    A = np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])
    g = v[6:9]
    c = -np.linalg.solve(A, g)
    k = 1.0 + c @ A @ c
    M = A / k
    Wu = _sqrtm_spd(M)                      # 単位球へ
    R = float(np.linalg.det(M) ** (-1.0 / 6.0))
    return c, R * Wu, R


def fit_ellipse(P):
    """2D 楕円 (5 係数)。戻り値 (center[2], W[2x2], R) — W @ (p - c) が半径 R の円。"""
    P = np.asarray(P, float)
    x, y = P[:, 0], P[:, 1]
    D = np.stack([x * x, y * y, 2 * x * y, 2 * x, 2 * y], axis=1)
    v, *_ = np.linalg.lstsq(D, np.ones(len(P)), rcond=None)
    A = np.array([[v[0], v[2]], [v[2], v[1]]])
    g = v[3:5]
    c = -np.linalg.solve(A, g)
    k = 1.0 + c @ A @ c
    M = A / k
    Wu = _sqrtm_spd(M)
    R = float(np.linalg.det(M) ** (-1.0 / 4.0))
    return c, R * Wu, R


def fit_sphere(X):
    """中心と半径だけ (hard-iron のみ)。x^2+y^2+z^2 = 2c.x + k を線形に解く。戻り値 (c, I, R)。"""
    X = np.asarray(X, float)
    n = X.shape[1]
    D = np.hstack([2 * X, np.ones((len(X), 1))])
    b = np.sum(X * X, axis=1)
    v, *_ = np.linalg.lstsq(D, b, rcond=None)
    c = v[:n]
    R = float(math.sqrt(max(1e-12, v[n] + c @ c)))
    return c, np.eye(n), R


def plane_basis(X):
    """点群の主成分。戻り値 (mean, U[3x3], s[3]) — U の列 0,1 が面内、列 2 が法線 (右手系)。"""
    X = np.asarray(X, float)
    m = X.mean(axis=0)
    C = np.cov((X - m).T)
    w, V = np.linalg.eigh(C)                # 昇順
    U = V[:, ::-1].copy()
    if np.linalg.det(U) < 0:
        U[:, 2] *= -1
    return m, U, np.sqrt(np.maximum(w[::-1], 0))


def rot_a_to_b(a, b):
    """単位ベクトル a を b へ回す最小の回転行列。"""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    s = float(np.linalg.norm(v))
    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        # 180 度: a に直交する軸まわり
        ax = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0, 1.0, 0])
        ax = np.cross(a, ax)
        ax /= np.linalg.norm(ax)
        return 2 * np.outer(ax, ax) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1 - c) / (s * s))


# ---------------------------------------------------------------------
# 地磁気の較正
# ---------------------------------------------------------------------
def heading_coverage(angles, n_sectors=12):
    """方位の何区画を通ったか (0..n)。"""
    k = np.floor((np.asarray(angles) % (2 * math.pi)) / (2 * math.pi / n_sectors)).astype(int)
    return int(len(set(k.tolist())))


def mag_heading(bx, by):
    """sensor_fusion (fusion_ekf.mag_heading) と同じ定義: 車体 x 前 / y 左のとき、左回りで増える。"""
    return np.arctan2(-np.asarray(by), np.asarray(bx))


def gyro_slope(t_mag, heading, t_gyro, gz, bias=0.0):
    """地磁気の方位の変化とジャイロ積分の変化を比べた傾き (+1 なら向きが合っている、-1 なら鏡像)。

    戻り値 (slope, total_rotation_rad)。回転が足りなければ (nan, rot)。
    """
    t_gyro = np.asarray(t_gyro, float)
    gz = np.asarray(gz, float) - bias
    if len(t_gyro) < 10 or len(t_mag) < 10:
        return float('nan'), 0.0
    yaw = np.concatenate([[0.0], np.cumsum(0.5 * (gz[1:] + gz[:-1]) * np.diff(t_gyro))])
    yaw_at = np.interp(t_mag, t_gyro, yaw)
    h = np.unwrap(np.asarray(heading, float))
    rot = float(np.max(yaw_at) - np.min(yaw_at))
    if rot < math.radians(90):
        return float('nan'), rot
    A = np.stack([yaw_at - yaw_at.mean(), np.ones_like(yaw_at)], axis=1)
    sl, _ = np.linalg.lstsq(A, h - h.mean(), rcond=None)[0]
    return float(sl), rot


class MagCal:
    """較正結果。offset_ut は raw (/imu/mag_raw) の軸、S は raw → 補正後 (imu_link、水平出し済み)。"""

    def __init__(self, offset_ut, S, model, radius_ut, axes='identity'):
        self.offset_ut = np.asarray(offset_ut, float)
        self.S = np.asarray(S, float)
        self.model = model
        self.radius_ut = float(radius_ut)
        self.axes = axes

    def apply(self, raw_ut):
        return (np.asarray(raw_ut, float) - self.offset_ut) @ self.S.T

    def to_yaml_dict(self):
        return {'mag_offset': (self.offset_ut * 1e-6).tolist(),
                'mag_softiron_matrix': self.S.tolist()}


def calibrate_mag(raw_ut, model='auto', P=P_IDENT, level_up=None, flat_ratio=0.25):
    """生の地磁気 [uT] (N x 3、/imu/mag_raw の軸) から較正を求める。

    model: 'auto' | 'ellipsoid' (3D) | 'ellipse' (水平だけ) | 'sphere' | 'circle'
    P: raw → imu_link の追加の並べ替え (通常 P_IDENT。ノードが並べ替えていない生の AK8963 なら P_AK8963)
    level_up: 3D のときの水平出しに使う「上」方向 (imu_link、加速度の静止平均)。None なら水平出ししない
    flat_ratio: 主成分の最小/最大がこれ未満なら「水平に回しただけ」とみなす (auto のとき)

    戻り値 (MagCal, info dict)
    """
    X = np.asarray(raw_ut, float) @ np.asarray(P, float).T     # imu_link の軸で考える
    m, U, s = plane_basis(X)
    ratio = float(s[2] / max(s[0], 1e-9))
    if model == 'auto':
        model = 'ellipsoid' if ratio >= flat_ratio else 'ellipse'
    info = {'pca_std_ut': s.tolist(), 'flat_ratio': ratio, 'model': model}

    if model in ('ellipsoid', 'sphere'):
        c, W, R = fit_ellipsoid(X) if model == 'ellipsoid' else fit_sphere(X)
        L = np.eye(3)
        if level_up is not None:
            L = rot_a_to_b(level_up, [0, 0, 1.0])
            info['level_tilt_deg'] = math.degrees(math.acos(
                max(-1.0, min(1.0, float(np.asarray(level_up) @ [0, 0, 1.0] / np.linalg.norm(level_up))))))
        S_imu = L @ W
        cal_off_imu = c
    else:
        # 水平面 = 主成分の面。法線は imu_link の +z 側 (上) に向ける
        n = U[:, 2]
        if n[2] < 0:
            U = U @ np.diag([1.0, -1.0, -1.0])
            n = U[:, 2]
        p2 = (X - m) @ U[:, :2]
        c2, W2, R = fit_ellipse(p2) if model == 'ellipse' else fit_sphere(p2)
        # 面内の中心を 3D に戻す。法線方向のオフセットは決まらないので「平均」= 補正後の鉛直成分 0
        cal_off_imu = m + U[:, :2] @ c2
        Wfull = U @ np.block([[W2, np.zeros((2, 1))], [np.zeros((1, 2)), np.ones((1, 1))]]) @ U.T
        # 面を水平へ (法線 → +z)。水平に回した面がそのまま車の水平面
        L = rot_a_to_b(n, [0, 0, 1.0])
        info['level_tilt_deg'] = math.degrees(math.acos(max(-1.0, min(1.0, float(n[2])))))
        S_imu = L @ Wfull
    # raw(AK) → imu: corrected = S_imu (P raw - c_imu) = S_imu P (raw - P^T c_imu)
    S = S_imu @ P
    off_ak = np.asarray(P, float).T @ cal_off_imu
    axes = 'ak8963' if np.allclose(P, P_AK8963) else ('identity' if np.allclose(P, P_IDENT) else 'custom')
    cal = MagCal(off_ak, S, model, R, axes)
    info['radius_ut'] = R
    return cal, info


def mag_quality(raw_ut, cal, horizontal=None):
    """補正後の大きさのばらつき [%] (標準偏差 / 平均)。horizontal=True なら水平成分だけで見る。"""
    C = cal.apply(raw_ut)
    if horizontal is None:
        horizontal = cal.model in ('ellipse', 'circle')
    mag = np.hypot(C[:, 0], C[:, 1]) if horizontal else np.linalg.norm(C, axis=1)
    return float(100.0 * np.std(mag) / max(np.mean(mag), 1e-9)), float(np.mean(mag))


def raw_spread(raw_ut, horizontal_axes=None):
    """補正前の参考値: 中心を原点とみなした大きさのばらつき [%]。"""
    X = np.asarray(raw_ut, float)
    if horizontal_axes is not None:
        X = X[:, horizontal_axes]
    r = np.linalg.norm(X, axis=1)
    return float(100.0 * np.std(r) / max(np.mean(r), 1e-9))


def declination_from_poses(yaws_rad, bx, by):
    """地図上の既知の向き yaw_i に車を置いたときの補正後の水平磁場 (bx_i, by_i) から
    fusion.yaml の mag_declination_deg を出す。

    sensor_fusion: z = wrap(mag_heading(bx, by) + decl) が地図上のヨー → decl = yaw + atan2(by, bx)
    戻り値 dict: decl_deg, spread_deg (各姿勢の食い違い), slope (+1 正常 / -1 鏡像、2 姿勢以上のとき)
    """
    yaws = np.asarray(yaws_rad, float)
    a = np.arctan2(np.asarray(by, float), np.asarray(bx, float))
    d = wrap_pi(yaws + a)
    out = {'decl_deg': math.degrees(circ_mean(d)),
           'per_pose_deg': np.degrees(d).tolist(),
           'spread_deg': math.degrees(float(np.max(np.abs(wrap_pi(d - circ_mean(d)))))) if len(d) > 1 else 0.0,
           'slope': float('nan')}
    if len(yaws) >= 2 and np.ptp(np.unwrap(yaws)) > math.radians(45):
        # 正しければ a = decl - yaw (傾き -1)、鏡像なら a = c + yaw (+1)。符号を反して返す
        # 隣どうしの姿勢の角度差で見る (wrap の影響を避ける)。姿勢の差は 180 度未満にしておくこと
        yu = np.unwrap(yaws)
        dy = np.diff(yu)
        diffs = wrap_pi(np.diff(a)) / np.where(np.abs(dy) > 1e-6, dy, np.nan)
        out['slope'] = float(-np.nanmedian(diffs))
    return out


def disturbance(base_ut, loaded_ut):
    """2 組の補正後の地磁気 (N x 3) の平均の差。戻り値 (|dB| uT, 水平の |dB| uT, 方位の変化 deg)。"""
    b = np.mean(np.asarray(base_ut, float), axis=0)
    l_ = np.mean(np.asarray(loaded_ut, float), axis=0)
    d = l_ - b
    hb = math.atan2(b[1], b[0])
    hl = math.atan2(l_[1], l_[0])
    return float(np.linalg.norm(d)), float(math.hypot(d[0], d[1])), \
        math.degrees(float(wrap_pi(hl - hb)))


# ---------------------------------------------------------------------
# IMU
# ---------------------------------------------------------------------
def tilt_from_accel(a):
    """静止時の加速度 (imu_link、重力の反作用で +z が上) から roll / pitch [deg]。"""
    ax, ay, az = [float(v) for v in a]
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return roll, pitch


def drift_rate(t, yaw):
    """ヨー角の時系列から傾き [rad/s] (unwrap して直線フィット)。"""
    t = np.asarray(t, float)
    y = np.unwrap(np.asarray(yaw, float))
    if len(t) < 3:
        return float('nan')
    A = np.stack([t - t[0], np.ones_like(t)], axis=1)
    return float(np.linalg.lstsq(A, y, rcond=None)[0][0])


# ---------------------------------------------------------------------
# 直線・LiDAR
# ---------------------------------------------------------------------
def fit_line_tls(P):
    """全最小二乗の直線。戻り値 (点 c, 方向 u, 法線 n, rms)。"""
    P = np.asarray(P, float)
    c = P.mean(axis=0)
    _, s, Vt = np.linalg.svd(P - c, full_matrices=False)
    u = Vt[0]
    n = np.array([-u[1], u[0]])
    rms = float(np.sqrt(np.mean(((P - c) @ n) ** 2)))
    return c, u, n, rms


def ransac_line(P, thresh=0.02, iters=300, seed=0, min_inliers=10):
    """外れ値 (支柱・脚・他の物) に強い直線。戻り値 (inlier mask, (c,u,n,rms)) または (None, None)。"""
    P = np.asarray(P, float)
    if len(P) < min_inliers:
        return None, None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        i, j = rng.choice(len(P), 2, replace=False)
        d = P[j] - P[i]
        L = np.linalg.norm(d)
        if L < 0.05:
            continue
        n = np.array([-d[1], d[0]]) / L
        inl = np.abs((P - P[i]) @ n) < thresh
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < min_inliers:
        return None, None
    return best, fit_line_tls(P[best])


def line_dist_angle(c, u):
    """原点から直線までの距離と、直線の向き (−90..90 度に畳んだ [rad])。"""
    n = np.array([-u[1], u[0]])
    d = abs(float(c @ n))
    ang = math.atan2(u[1], u[0])
    if ang > math.pi / 2:
        ang -= math.pi
    elif ang < -math.pi / 2:
        ang += math.pi
    return d, ang


def scan_points(angles, ranges, rmin, rmax, amin, amax):
    a = np.asarray(angles, float)
    r = np.asarray(ranges, float)
    ok = np.isfinite(r) & (r > rmin) & (r < rmax) & (a >= amin) & (a <= amax)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def lidar_mount_from_walls(side=None, front=None):
    """壁の観測から取付を出す。

    side  = (which, d_sensor, ang_sensor, D_true)   which='left'|'right'。車体と平行な横の壁
    front = (d_sensor, ang_sensor, D_true)            車体と直角な前の壁 (ang は面の向き ≈ ±90度)
      d_sensor: LiDAR 中心から壁までの距離、ang_sensor: センサ座標での壁の向き
      D_true:   base_link (車体中心) から壁面までの実測距離
    base 座標で壁の向きは横なら 0、前なら 90 度。センサ角 + yaw = base 角 → yaw = −ang (横)。
    戻り値 dict (yaw_rad, y_m, x_m のうち求まったもの)
    """
    out = {}
    yaws = []
    if side is not None:
        which, d, ang, D = side
        yaws.append(-ang)
        out['y_m'] = (D - d) if which == 'left' else (d - D)
    if front is not None:
        d, ang, D = front
        a = ang - math.copysign(math.pi / 2, ang) if ang != 0 else -math.pi / 2
        yaws.append(-a)
        out['x_m'] = D - d
    if yaws:
        out['yaw_rad'] = float(np.mean(yaws))
        if len(yaws) == 2:
            out['yaw_disagree_deg'] = math.degrees(abs(yaws[0] - yaws[1]))
    return out


# ---------------------------------------------------------------------
# 車輪速・旋回半径・スロットル
# ---------------------------------------------------------------------
def tire_diameter_from(true_m, measured_m, current_d):
    """手順書 2. の式: 新 tire_diameter_m = 現在値 × (真の距離 / 表示の距離)。"""
    if measured_m <= 1e-6:
        raise ValueError("車輪の距離が 0 (RPM センサが数えていない)")
    return float(current_d * true_m / measured_m)


def turn_radius(v, yaw_rate):
    """定常円旋回の半径 R = v / ω (中央値で外れ値に強く)。"""
    v = np.asarray(v, float)
    w = np.asarray(yaw_rate, float)
    ok = np.abs(w) > 0.05
    if ok.sum() < 5:
        return float('nan')
    return float(np.median(v[ok] / np.abs(w[ok])))


def steer_angle_from_radius(R, wheelbase):
    """自転車モデル: δ = atan(L / R)。"""
    return float(math.atan(wheelbase / R))


def detect_start(levels, speeds, thresh):
    """階段状に指令を上げたときの各段の速さから「動き始めた段」を返す (無ければ None)。
    1 段だけの瞬間的な跳ね (ノイズ) を避けるため、次の段も thresh を超えていることを求める
    (最後の段なら単独で可)。"""
    sp = np.abs(np.asarray(speeds, float))
    for i in range(len(sp)):
        if sp[i] > thresh and (i == len(sp) - 1 or sp[i + 1] > thresh):
            return levels[i]
    return None


# ---------------------------------------------------------------------
# 測距 (ToF・超音波)
# ---------------------------------------------------------------------
def range_stats(t, r, true_m=None, max_range=None, expected_hz=None, outlier_m=0.05, outlier_frac=0.15):
    """1 本のセンサの 1 つの距離での読みを数値化する。

    r に inf/nan があれば「途切れ」(FW は読めないとき 0xFFFF → bridge が +inf で出す)。
    true_m を与えると: 中央値のずれ (オフセット)、外れ (|r-真| > max(outlier_m, frac×真)) の割合。
    true_m=None で max_range を与えると「何も無い所」の試験: 有限の読み (誤検出) の割合。
    """
    t = np.asarray(t, float)
    r = np.asarray(r, float)
    n = len(r)
    out = {'n': int(n)}
    if n == 0:
        return out
    fin = np.isfinite(r)
    out['dropout_pct'] = 100.0 * float(1 - fin.mean())
    if n > 1:
        dur = float(t[-1] - t[0])
        out['rate_hz'] = (n - 1) / dur if dur > 0 else float('nan')
        dt = np.diff(t)
        out['max_gap_s'] = float(dt.max())
        if expected_hz:
            out['gaps'] = int(np.sum(dt > 3.0 / expected_hz))
    # 連続した途切れの最長
    run = best = 0
    for f in fin:
        run = 0 if f else run + 1
        best = max(best, run)
    out['max_dropout_run'] = int(best)
    rf = r[fin]
    if len(rf):
        med = float(np.median(rf))
        out['median_m'] = med
        out['sd_m'] = float(np.std(rf))
        out['mad_m'] = float(1.4826 * np.median(np.abs(rf - med)))
        out['p05_m'] = float(np.percentile(rf, 5))
        out['p95_m'] = float(np.percentile(rf, 95))
    if true_m is not None and len(rf):
        out['offset_m'] = out['median_m'] - true_m
        tol = max(outlier_m, outlier_frac * true_m)
        out['outlier_pct'] = 100.0 * float(np.mean(np.abs(rf - true_m) > tol)) * fin.mean()
        out['bad_pct'] = out['outlier_pct'] + out['dropout_pct']
    if true_m is None and max_range is not None:
        out['false_pct'] = 100.0 * float(np.mean(fin & (r < 0.9 * max_range)))
    return out


def linear_fit(x, y):
    """y = a x + b。戻り値 (a, b, rms)。"""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    A = np.stack([x, np.ones_like(x)], axis=1)
    (a, b), *_ = np.linalg.lstsq(A, y, rcond=None)
    rms = float(np.sqrt(np.mean((A @ [a, b] - y) ** 2)))
    return float(a), float(b), rms
