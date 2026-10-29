#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
弧長刻み MPPI ソルバ (ROS 非依存の純関数)。

決勝台帳 v2 の実行層 (SS5)。予選・決勝の両構成がこの 1 本を通る。
ROS 側 (mppi_controller.py) は購読と publish だけを持つ薄い殻で、
単体ハーネス (tools/mppi_isolated.py) と不変量試験が呼ぶのはここ。

設計上の約束 (台帳 M0〜M4):
  - seed を引数に取り、同一入力 + 同一 seed で bit-exact に再現する (Q3)。
  - 刻みは時間ではなく弧長: dt = arc_step / max(v, v_floor)。速度が落ちても
    先読み距離が縮まないので、低速縮退のしきい値が 0.39 → 0.09 m/s に下がる (M3)。
  - 雑音はロールアウトの「前」に低域通過する (LP-MPPI)。後段で平滑するのと
    違い、実現できない操舵列を最初から作らない。
  - ロールアウトにアクチュエータ (実現率・一次遅れ τ・レート上限) を入れる。
    ここを省くと「ゲイン往復も遅れも無い世界」になり、単体試験が実装欠陥を
    掴めない (AIチャレンジで実測済みの穴)。
  - 予測内の加速度上限 rollout_a_max は指令の上限と別に持つ。予測で
    加速しすぎると他車に追いつく予測になりコスト差が消える。
  - 返す予測軌跡は u_nom を 1 本転がしたもの。最小コストのサンプルを
    返すと「一度も指令していない軌道」と実車を比べることになる。
  - 予選構成と決勝構成の差は「rivals が空か」「offset が 0 か」「設定値」
    だけ。if 予選 のような分岐は書かない (M5)。rivals が空なら他車項の
    計算がそのまま 0 になる。

コスト 9 項 (M4)。重みは「許容限界で 1.0」に正規化し、項間は等価交換
レートの宣言で結んだ導出値 (掃引の初期値):
  追従(横) w_cte・追従(向き) w_head・速度 w_v・壁 w_wall・他車 w_obs・
  コリドー w_bound・舵の変化 w_dsteer・舵の大きさ w_steer・終端 w_term
"""

import math

import numpy as np

# ---------------------------------------------------------------------
# 既定パラメータ (台帳の設計値)。導出根拠は台帳 M2 / M4 / M6。
# ---------------------------------------------------------------------
DEFAULT_PARAMS = dict(
    # サンプリング
    n_samples=96,            # K
    n_steps=15,              # N
    arc_step_m=0.10,         # 弧長刻み → 先読み 1.50 m (車体長の 3.19 倍)
    arc_v_floor=0.30,        # dt = arc_step / max(v, これ)
    dt_max_s=0.35,           # dt の上限 (v→0 での発散防止)
    # 二段の刻み (G0 ③・2026-09-26): 先頭 n_steps1 歩は arc_step_m、以降は arc_step2_m。
    # arc_step2_m=0 か n_steps1=0 で無効 (従来と bit-exact)。高速では 1.5 m 先読みが
    # 0.3 s しか無く sim で壁に当たる (現在地 #49) ので、遠方を粗く見る選択肢。
    arc_step2_m=0.0,
    n_steps1=0,
    # 距離減衰 γ: ステップ n のコストに γ^n を掛ける (1.0 で無効・従来と bit-exact)。
    cost_decay=1.0,
    sigma_steer=0.10,        # δmax 0.42 の 24%
    sigma_speed=0.15,        # 速度許容誤差 0.20 の 0.75 倍
    # 温度。λ 固定だとコスト分散が場面で 2 桁動く (直線とヘアピン) ため、
    # N_eff を帯に収める λ を毎周期二分探索で選ぶ (Phase 0 の掃引で決定:
    # 固定 λ=3 はヘアピンで N_eff≈1、λ=30 は直線で N_eff≈0.7K に飽和した)。
    lambda_temp=3.0,         # λ の下限
    neff_target_frac=0.15,   # N_eff の狙い (K に対する割合)
    neff_adapt=True,         # False で固定 λ (bit-exact 回帰の比較用)
    lp_cutoff_hz=4.0,        # ロールアウト前の雑音低域通過 (LP-MPPI)
    smooth_window=5,         # 後段の時間方向平滑
    # 速度指令は先頭 v_out_steps 手の速度の平均 (2026-10-15)。1 = 従来 (先頭の 1 手だけ)。先頭の 1 手は雑音で毎周期
    # ±0.15 m/s ほど揺れ、実機ではその谷で全開ブレーキが入っていた (docs/next_steps「10/15 なめらかな速度」)
    v_out_steps=1,
    # ウォームスタートの進め方。'step': 毎周期 1 刻み (0.10 m) ずらす (従来)。
    # 'arc': 実際に進んだ弧長 v0·cycle_dt だけ (端数補間で) ずらす。30 Hz で
    # v=1.5 m/s なら 1 周期 0.05 m = 半刻みしか進まないので、'step' は名目
    # 列を車より 2 倍速く前送りしている (低速では 6 倍)。仮説: この
    # ずれが操舵の揺れの源 (sim で検証する)。
    warm_shift='step',
    cycle_dt_s=1.0 / 30.0,
    # 車両・アクチュエータ (★実現率と τ は Phase 2 で実測して差し替える)
    wheelbase_m=0.210,
    max_steer_rad=0.42,
    max_steer_rad_right=-1.0,   # 右 (負の舵) の上限 [rad]。負なら max_steer_rad と同じ (左右対称)
    steer_realization=1.0,   # 指令舵角 → 実現舵角のゲイン
    steer_realization_right=-1.0,  # 右 (負の舵) だけ別の実現率。負なら steer_realization と同じ (左右対称)
    steer_tau_s=0.06,        # サーボ一次遅れ
    steer_rate_rps=6.0,      # 舵レート上限 [rad/s] (cmd_arbiter の slew と同値)
    # 予測内の加減速 [m/s²]。プラント (モーター律速 2.4 / 制動 2.5〜4) に
    # 合わせる。台帳の rollout_a_max 0.35 をそのまま使うと予測内の速度が
    # ほぼ動かず、速度コストがサンプル間で無差別になり、速度指令が雑音の
    # ランダムウォークに退化する (単体ハーネスで実測: コーナーで勝手に加速)。
    # 「予測で他車に追いつきすぎない」意図は加速側を控えめにして残す。
    rollout_a_accel=1.2,
    rollout_a_decel=2.5,
    v_max_mps=3.0,
    # 速度サンプルの上限を目標から分離する余白。目標がそのまま上限だと
    # サンプルが下にしか振れず、加重平均が構造的に目標を下回る
    # (AIチャレンジ実測: 達成速度が目標の 85% に留まった)。指令は
    # v_target[0] でクリップするので、余白が速度超過になることはない。
    v_cmd_headroom=0.3,
    # 幾何 (M6)
    disc_radius_m=0.095,             # 自車半幅 = ディスク半径 (厳密に覆う)
    disc_centers_m=(0.0, 0.14, 0.28),  # base_link からの前方オフセット
    wall_floor_m=0.123,      # 壁余裕の物理下限 = 半幅 0.095 + ヨー張り出し 0.028
    wall_inf_m=0.25,         # 壁コストが立ち上がる余裕 (d_inf)
    rival_d_safe_m=0.365,    # 他車との実効安全距離 (中心間)
    corridor_half_m=0.30,    # コリドー帯の半幅 b (追い越し中は広げる)
    # コスト重み (M4: 正規化 + 等価交換レートからの導出値)
    w_cte=26.3,              # = 1 / 0.195²
    # 1.0 になるのは Δψ = 0.32 rad。台帳の宣言値 25 (Δψ 0.20) は横誤差項と
    # ヘアピンで競合し、sim で接触と舵の揺れを生んだ (2026-09-13 掃引で 10 に)。
    w_head=10.0,
    w_v=25.0,                # 1.0 になるのは Δv = 0.20 m/s
    # 速度コストの非対称化。対称のままだと「止まって他車を避ける」コスト
    # (25·1.2²/step) が「接触して突き抜ける」コスト (10/step) を上回り、
    # 正面の静止他車で原理的に減速しない (陽性対照で実測 = w_obs が
    # 一桁小さい穴と同型)。目標未満側を 1/4 にして減速の自由を残す。
    w_v_under_frac=0.25,
    w_wall=61.6,             # = w_cte·e_max² / (d_inf − floor)²
    # 壁の硬い障壁。車体外周〜壁の余裕 room が wall_hard_m を割ったぶんに強く効かせる。
    # w_wall だけだと接触の瞬間でも 61.6·0.25² = 3.9/step で、コリドーの枠 (w_bound 800) を 0.07 m 出る
    # コストと釣り合う。⇒ 実物の壁が参照線を越えて食い込むと (地図と実物の食い違い)、枠を守って壁を擦る。
    # 見えている壁は仮想の枠より優先する: room=0 で w_wall_hard·wall_hard_m² が枠を 0.10 m 出るコスト (8) を
    # 上回るように置く。0 で無効 (従来どおり)。
    # ★2026-09-20 sim A/B で不採用: 800 / 3200 とも地図どおりで cte が倍 (0.18 → 0.28〜0.39)、食い違い条件では
    #   車体接触が 3 → 5〜9 回に増えた (急峻なコストで重みが少数のサンプルへ偏る)。実験の再現用に残すだけ。使わないこと。
    w_wall_hard=0.0,
    wall_hard_m=0.06,
    w_obs=10.0,              # 宣言: 接触 = 追従限界の 10 倍
    w_bound=800.0,           # 宣言: 逸脱 0.05 m = 2 倍 → 2 / 0.05²
    # Δδ の許容は 0.15 rad/step (≈ 2 rad/s)。台帳初期値の 0.05 rad/step
    # (w=400) はサーボ実力 (6 rad/s × dt ≈ 0.4 rad/step) の 1/8 で、
    # ヘアピンの切り込みを原理的に殺していた (Phase 0 のコスト分解で検出)。
    # 実現可能性の担保は LP フィルタとロールアウト内レート上限の仕事。
    w_dsteer=44.0,           # = 1 / 0.15²

    w_steer=1.13,            # δ = 0.42 rad で 0.2
    w_term=2.0,              # 終端は追従項を 2 倍
)


class SolveResult:
    """solve() の戻り値。"""
    __slots__ = ('steer_rad', 'speed_mps', 'u_nom', 'traj_xy',
                 'n_eff', 'diag', 'costs', 'details')

    def __init__(self):
        self.steer_rad = 0.0
        self.speed_mps = 0.0
        self.u_nom = None        # (N, 2) 次周期の種 (warm start 用)
        self.traj_xy = None      # (N+1, 2) u_nom を 1 本転がした予測軌跡
        self.n_eff = 0.0
        self.diag = {}           # 陽性対照カウンタ等
        self.costs = None        # (K,) 各ロールアウトの総コスト
        self.details = None      # return_details=True のときだけ項別コスト


# ---------------------------------------------------------------------
# 参照線
# ---------------------------------------------------------------------
def ref_arrays(ref_xy):
    """
    参照線 [(x,y),...] (車体座標・前方) を線分配列に前処理する。

    戻り値: dict(ax, ay, bx, by, tx, ty, seg_len) 各 (M,) ndarray
    tx/ty は単位接線。閉ループの継ぎ目は呼び出し側 (route_guide) が
    既に「前方の断片」として切り出しているので、ここでは扱わない。
    """
    p = np.asarray(ref_xy, dtype=np.float64)
    if p.ndim != 2 or len(p) < 2:
        return None
    a, b = p[:-1], p[1:]
    d = b - a
    seg = np.hypot(d[:, 0], d[:, 1])
    ok = seg > 1e-9
    if not np.any(ok):
        return None
    a, b, d, seg = a[ok], b[ok], d[ok], seg[ok]
    return dict(ax=a[:, 0], ay=a[:, 1], bx=b[:, 0], by=b[:, 1],
                tx=d[:, 0] / seg, ty=d[:, 1] / seg, seg_len=seg)


def ref_errors(px, py, psi, ref):
    """
    点群 (px, py, psi) の参照線に対する 符号付き横偏差 e と方位偏差 Δψ。

    e は接線の左が正。最近傍線分への射影で測る (ヘアピンで x が単調で
    なくなるため「同じ x での差」は使えない)。
    px/py/psi: (...,) ndarray。戻り値も同形。
    """
    ax, ay = ref['ax'], ref['ay']
    tx, ty = ref['tx'], ref['ty']
    seg = ref['seg_len']

    p = np.stack([np.ravel(px), np.ravel(py)], axis=1)      # (P, 2)
    rel_x = p[:, 0:1] - ax[None, :]                          # (P, M)
    rel_y = p[:, 1:2] - ay[None, :]
    t = np.clip((rel_x * tx[None, :] + rel_y * ty[None, :]) / seg[None, :],
                0.0, 1.0) * seg[None, :]
    cx = ax[None, :] + t * tx[None, :]
    cy = ay[None, :] + t * ty[None, :]
    d2 = (p[:, 0:1] - cx) ** 2 + (p[:, 1:2] - cy) ** 2
    i = np.argmin(d2, axis=1)                                # (P,)
    rows = np.arange(len(p))
    dx = p[:, 0] - cx[rows, i]
    dy = p[:, 1] - cy[rows, i]
    # 符号: 接線との外積 (左が正)
    e = tx[i] * dy - ty[i] * dx
    ref_psi = np.arctan2(ty[i], tx[i])
    dpsi = np.ravel(psi) - ref_psi
    dpsi = np.arctan2(np.sin(dpsi), np.cos(dpsi))
    return e.reshape(np.shape(px)), dpsi.reshape(np.shape(px))


# ---------------------------------------------------------------------
# SDF (符号付き距離場)
# ---------------------------------------------------------------------
def sdf_lookup(sdf, x, y):
    """
    SDF 格子から距離 [m] を引く (最近傍)。格子外は 0 (= 壁扱い、安全側)。

    sdf: dict(dist=(nx,ny) ndarray [m], x0, y0, res)
    """
    d = sdf['dist']
    nx, ny = d.shape
    i = ((np.ravel(x) - sdf['x0']) / sdf['res']).astype(np.int64)
    j = ((np.ravel(y) - sdf['y0']) / sdf['res']).astype(np.int64)
    inside = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
    out = np.zeros(i.shape, dtype=np.float64)
    out[inside] = d[i[inside], j[inside]]
    return out.reshape(np.shape(x))


# ---------------------------------------------------------------------
# 他車カプセル
# ---------------------------------------------------------------------
def capsule_distance(px, py, cap):
    """
    点群から他車カプセル (線分 + 半径) 表面までの距離。

    cap: dict(x, y, yaw, half_len, radius) 車体座標。
    戻り値は「表面までの距離」(中心線までの距離 − radius)。負なら食い込み。
    """
    c, s = math.cos(cap['yaw']), math.sin(cap['yaw'])
    hx, hy = c * cap['half_len'], s * cap['half_len']
    ax, ay = cap['x'] - hx, cap['y'] - hy
    dxs = 2.0 * hx, 2.0 * hy
    L2 = max(1e-9, dxs[0] ** 2 + dxs[1] ** 2)
    rx = np.ravel(px) - ax
    ry = np.ravel(py) - ay
    t = np.clip((rx * dxs[0] + ry * dxs[1]) / L2, 0.0, 1.0)
    dx = rx - t * dxs[0]
    dy = ry - t * dxs[1]
    d = np.hypot(dx, dy) - cap['radius']
    return d.reshape(np.shape(px))


def predict_rivals(rivals, ref, horizon_times, lat_tau_s=0.6):
    """
    他車の予測位置列 (経路フレーム外挿・横だけ飽和)。

    rivals: [dict(x, y, yaw, vx, vy, half_len, radius), ...] 車体座標。
    horizon_times: (N,) 各ステップの絶対時刻 [s]。
    戻り値: [ [cap_at_t0, cap_at_t1, ...], ... ] rival ごとの時刻別カプセル。

    縦 (参照方位) は等速でいっぱいまで、横は時定数 lat_tau_s で頭打ち。
    旋回中の他車が「走路を斜めに横断する幻」を作らないための飽和。
    保険: 参照方位と他車の進行方向が 90 度以上食い違うとき (継ぎ目で
    接線が壊れているとき) は他車の進行方向を軸にする = 素直な等速外挿。
    """
    out = []
    for rv in rivals or []:
        vx, vy = rv.get('vx', 0.0), rv.get('vy', 0.0)
        v = math.hypot(vx, vy)
        # 他車位置での参照方位
        if ref is not None:
            _, dpsi = ref_errors(np.array([rv['x']]), np.array([rv['y']]),
                                 np.array([0.0]), ref)
            psi_ref = -float(dpsi[0])   # ref_psi = 0 − dpsi
        else:
            psi_ref = math.atan2(vy, vx) if v > 1e-6 else 0.0
        if v > 1e-6:
            ang = math.atan2(vy, vx) - psi_ref
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if abs(ang) > math.pi / 2.0:
                psi_ref = math.atan2(vy, vx)   # 継ぎ目の保険
        c, s = math.cos(psi_ref), math.sin(psi_ref)
        v_lon = vx * c + vy * s
        v_lat = -vx * s + vy * c
        caps = []
        for t in horizon_times:
            d_lon = v_lon * t
            d_lat = v_lat * lat_tau_s * (1.0 - math.exp(-t / lat_tau_s))
            caps.append(dict(x=rv['x'] + d_lon * c - d_lat * s,
                             y=rv['y'] + d_lon * s + d_lat * c,
                             yaw=rv.get('yaw', psi_ref),
                             half_len=rv.get('half_len', 0.125),
                             radius=rv.get('radius', 0.110)))
        out.append(caps)
    return out


# ---------------------------------------------------------------------
# ソルバ本体
# ---------------------------------------------------------------------
def solve(state, ref_xy, sdf, params=None, u_nom=None, rivals=None,
          lateral_offset=0.0, v_target=None, seed=0, noise=None,
          return_details=False):
    """
    1 周期ぶんの MPPI を解く。純関数: 同一入力 + 同一 seed で bit-exact。

    state          : (steer_real, v) いまの実舵角 [rad] と速度 [m/s]。
                     位置と方位は車体座標の原点 (0,0,0)。(steer, v, x0, y0, psi0) と渡すと
                     ロールアウトをその姿勢から始める (舵のむだ時間の補償。参照線と SDF は車体座標のまま)。
    ref_xy         : [(x,y),...] 参照線 (車体座標・前方)。
    sdf            : dict(dist, x0, y0, res) 壁 SDF。None なら壁項を落とす
                     (呼び出し側はフォールバックへ切り替える判断をする)。
    u_nom          : (N,2) 前周期の種。None なら直進で初期化。
    rivals         : 他車リスト (空 = 予選構成。他車項が恒等的に 0 になる)。
    lateral_offset : 判断層からの横オフセット [m]。参照線からの目標横位置。
    v_target       : 目標速度 [m/s]。None なら現在速度維持。
    noise          : 試験用の雑音注入 (K,N,2)。通常は None (seed から生成)。
    """
    p = dict(DEFAULT_PARAMS)
    if params:
        p.update(params)
    K = int(p['n_samples'])
    N = int(p['n_steps'])
    L = p['wheelbase_m']

    steer0 = float(state[0])
    v0 = float(state[1])
    x0, y0, psi0 = (float(state[2]), float(state[3]), float(state[4])) if len(state) >= 5 else (0.0, 0.0, 0.0)
    if v_target is None:
        v_target = v0
    # v_target はスカラでも (N,) の地平プロファイルでもよい。
    # 制動はプロファイル側 (摩擦円 + 前方曲率) で表現する。
    v_target = np.broadcast_to(np.asarray(v_target, dtype=np.float64),
                               (N,)).copy()

    ref = ref_arrays(ref_xy)
    if ref is None:
        return None

    if u_nom is None:
        u_nom = np.zeros((N, 2), dtype=np.float64)
    u_nom = np.asarray(u_nom, dtype=np.float64).reshape(N, 2).copy()
    if p['warm_shift'] == 'arc':
        # 前周期の解 (未シフト) を、進んだ弧長ぶんだけ前送りして補間する
        f = min(float(N - 1), max(0.0, v0 * p['cycle_dt_s'] / p['arc_step_m']))
        idx = np.arange(N, dtype=np.float64) + f
        i0 = np.minimum(N - 1, np.floor(idx).astype(int))
        i1 = np.minimum(N - 1, i0 + 1)
        w1 = (idx - np.floor(idx))[:, None]
        u_nom = (1.0 - w1) * u_nom[i0] + w1 * u_nom[i1]
    # 速度はウォームスタートせず、毎周期 v_target 中心に振り直す。
    # 前周期の速度列を種にすると、コストと速度雑音の相関が弱い場面で
    # 速度指令がランダムウォークになり勝手に加速する (ハーネスで実測)。
    # 雑音は v_target からの局所変調 (壁・他車での減速) を担う。
    u_nom[:, 1] = v_target

    # --- ① 振る: 雑音を作り、ロールアウトの前に低域通過する (LP-MPPI) ---
    if noise is None:
        rng = np.random.Generator(np.random.PCG64(seed))
        noise = np.empty((K, N, 2), dtype=np.float64)
        noise[:, :, 0] = rng.normal(0.0, p['sigma_steer'], (K, N))
        noise[:, :, 1] = rng.normal(0.0, p['sigma_speed'], (K, N))
        noise[0, :, :] = 0.0        # サンプル 0 は雑音ゼロ (u_nom そのもの)
    else:
        noise = np.asarray(noise, dtype=np.float64).reshape(K, N, 2)

    # 低域通過は名目 dt (現在速度基準) の 1 次 IIR を前後 2 パス (零位相)。
    # 片方向だと遅れがそのまま探索の偏りになる (LP-MPPI の要点)。
    dt_nom = min(p['dt_max_s'], p['arc_step_m'] / max(v0, p['arc_v_floor']))
    alpha = dt_nom / (dt_nom + 1.0 / (2.0 * math.pi * p['lp_cutoff_hz']))
    noise_f = noise.copy()
    for sl in (range(N), range(N - 1, -1, -1)):           # 前向き → 後ろ向き
        lp = np.zeros((K, 2), dtype=np.float64)
        for n in sl:
            lp += alpha * (noise_f[:, n, :] - lp)
            noise_f[:, n, :] = lp

    # np.clip は関数ディスパッチが重い (プロファイル実測で solve の 2 割)。
    # ホットパスでは minimum/maximum を直接使う。
    u = u_nom[None, :, :] + noise_f                       # (K, N, 2)
    _smax_r = p['max_steer_rad'] if p.get('max_steer_rad_right', -1.0) < 0.0 else p['max_steer_rad_right']
    np.minimum(u[:, :, 0], p['max_steer_rad'], out=u[:, :, 0])
    np.maximum(u[:, :, 0], -_smax_r, out=u[:, :, 0])
    v_hi = min(p['v_max_mps'],
               float(v_target.max()) + p['v_cmd_headroom'])
    np.minimum(u[:, :, 1], v_hi, out=u[:, :, 1])
    np.maximum(u[:, :, 1], 0.0, out=u[:, :, 1])

    # --- ② 転がす: 弧長刻み + アクチュエータ入りの前進積分 ---
    x = np.full(K, x0)
    y = np.full(K, y0)
    psi = np.full(K, psi0)
    v = np.full(K, v0)
    steer = np.full(K, steer0)

    xs = np.empty((K, N))
    ys = np.empty((K, N))
    psis = np.empty((K, N))
    vs = np.empty((K, N))
    dts = np.empty((K, N))
    t_abs = np.empty((K, N))
    t_acc = np.zeros(K)

    tau = max(1e-3, p['steer_tau_s'])
    _real_r = p['steer_realization'] if p.get('steer_realization_right', -1.0) < 0.0 else p['steer_realization_right']
    n1 = int(p['n_steps1']) if (p['arc_step2_m'] > 0.0 and int(p['n_steps1']) > 0) else N
    for n in range(N):
        arc_n = p['arc_step_m'] if n < n1 else p['arc_step2_m']
        dt = np.minimum(p['dt_max_s'],
                        arc_n / np.maximum(v, p['arc_v_floor']))
        # アクチュエータ: 実現率 → 一次遅れ → レート上限
        tgt = np.where(u[:, n, 0] < 0.0, _real_r, p['steer_realization']) * u[:, n, 0]
        d_st = (tgt - steer) * np.minimum(1.0, dt / tau)
        lim = p['steer_rate_rps'] * dt
        steer = steer + np.minimum(lim, np.maximum(-lim, d_st))
        # 速度: 予測内の加減速上限 (指令の上限とは別)
        dv = np.minimum(p['rollout_a_accel'] * dt,
                        np.maximum(-p['rollout_a_decel'] * dt,
                                   u[:, n, 1] - v))
        v = np.maximum(0.0, v + dv)
        # 運動学自転車モデル (摩擦はロールアウトに入れない: M9)
        psi = psi + v * np.tan(steer) / L * dt
        x = x + v * np.cos(psi) * dt
        y = y + v * np.sin(psi) * dt
        t_acc = t_acc + dt
        xs[:, n], ys[:, n], psis[:, n] = x, y, psi
        vs[:, n], dts[:, n], t_abs[:, n] = v, dt, t_acc

    # --- ③ 採点する: 9 項 ---
    e, dpsi = ref_errors(xs, ys, psis, ref)               # (K, N)
    e_off = e - lateral_offset
    c_cte = p['w_cte'] * e_off ** 2
    c_head = p['w_head'] * dpsi ** 2
    dv_err = vs - v_target[None, :]
    c_v = p['w_v'] * np.where(dv_err > 0.0, 1.0,
                              p['w_v_under_frac']) * dv_err ** 2

    cps, sps = np.cos(psis), np.sin(psis)                 # ディスク位置で再利用
    if sdf is not None:
        room = None
        for off in p['disc_centers_m']:
            r = sdf_lookup(sdf, xs + off * cps, ys + off * sps) \
                - p['disc_radius_m']
            room = r if room is None else np.minimum(room, r)
        c_wall = p['w_wall'] * np.maximum(0.0, p['wall_inf_m'] - room) ** 2
        if p['w_wall_hard'] > 0.0:
            c_wall = c_wall + p['w_wall_hard'] * np.maximum(0.0, p['wall_hard_m'] - room) ** 2
    else:
        room = np.full((K, N), np.inf)
        c_wall = np.zeros((K, N))

    c_obs = np.zeros((K, N))
    rival_caps = predict_rivals(rivals, ref, t_abs.mean(axis=0)) \
        if rivals else []
    for caps in rival_caps:
        # カプセル (線分 + 半径) は方位が地平内で一定なので、線分ベクトルは
        # スカラ、中心だけ (N,)。ディスクごとに (K, N) を一括計算する
        # (ステップ毎ループはプロファイル実測で solve の 15% を占めた)。
        yaw0 = caps[0]['yaw']
        hx = math.cos(yaw0) * caps[0]['half_len']
        hy = math.sin(yaw0) * caps[0]['half_len']
        capx = np.array([c['x'] for c in caps])           # (N,)
        capy = np.array([c['y'] for c in caps])
        radius = caps[0]['radius']
        segx, segy = 2.0 * hx, 2.0 * hy
        L2 = max(1e-9, segx * segx + segy * segy)
        d = None
        for off in p['disc_centers_m']:
            rx = xs + off * cps - (capx - hx)[None, :]
            ry = ys + off * sps - (capy - hy)[None, :]
            t = (rx * segx + ry * segy) / L2
            np.minimum(t, 1.0, out=t)
            np.maximum(t, 0.0, out=t)
            dd = np.hypot(rx - t * segx, ry - t * segy) \
                - radius - p['disc_radius_m']
            d = dd if d is None else np.minimum(d, dd)
        c_obs += p['w_obs'] * np.maximum(
            0.0, 1.0 - d / p['rival_d_safe_m']) ** 2

    b = p['corridor_half_m']
    c_bound = p['w_bound'] * np.maximum(0.0, np.abs(e_off) - b) ** 2

    dsteer = np.diff(u[:, :, 0], axis=1, prepend=steer0)
    c_dsteer = p['w_dsteer'] * dsteer ** 2
    c_steer = p['w_steer'] * u[:, :, 0] ** 2

    step_cost = (c_cte + c_head + c_v + c_wall + c_obs + c_bound
                 + c_dsteer + c_steer)
    if p['cost_decay'] != 1.0:
        step_cost = step_cost * (p['cost_decay'] ** np.arange(N))[None, :]
    J = step_cost.sum(axis=1)
    J = J + p['w_term'] * (p['w_cte'] * e_off[:, -1] ** 2
                           + p['w_head'] * dpsi[:, -1] ** 2)

    # --- ④ 混ぜる: 指数重み平均。λ は N_eff が狙いの帯に入るよう選ぶ ---
    Jmin = float(J.min())
    dJ = J - Jmin

    def _neff(lam):
        wk = np.exp(-dJ / lam)
        wk = wk / wk.sum()
        return wk, 1.0 / float((wk * wk).sum())

    lam = float(p['lambda_temp'])
    w, n_eff = _neff(lam)
    if p['neff_adapt']:
        target = p['neff_target_frac'] * K
        lo, hi = lam, lam
        while _neff(hi)[1] < target and hi < 1e6:
            hi *= 4.0
        if hi > lam:
            for _ in range(24):                      # 二分探索 (決定的)
                mid = 0.5 * (lo + hi)
                if _neff(mid)[1] < target:
                    lo = mid
                else:
                    hi = mid
            lam = hi
            w, n_eff = _neff(lam)

    u_new = (w[:, None, None] * u).sum(axis=0)            # (N, 2)

    # --- ⑤ 平滑する: 時間方向の移動平均 (窓 smooth_window, 端は詰める) ---
    win = max(1, int(p['smooth_window']))
    if win > 1:
        half = win // 2
        sm = np.empty_like(u_new)
        for n in range(N):
            lo, hi = max(0, n - half), min(N, n + half + 1)
            sm[n] = u_new[lo:hi].mean(axis=0)
        u_new = sm
    u_new[:, 0] = np.clip(u_new[:, 0], -_smax_r, p['max_steer_rad'])
    u_new[:, 1] = np.clip(u_new[:, 1], 0.0, p['v_max_mps'])

    # --- ⑥ 出力: 先頭の 1 手。予測軌跡は u_nom を 1 本転がしたもの ---
    res = SolveResult()
    res.steer_rad = float(u_new[0, 0])
    # 指令は目標を超えない (余白 v_cmd_headroom は探索のためだけにある)
    m = max(1, min(N, int(p['v_out_steps'])))
    res.speed_mps = float(min(u_new[:m, 1].mean() if m > 1 else u_new[0, 1], v_target[0]))
    res.n_eff = n_eff
    res.costs = J

    # warm start: 1 歩進めて末尾複製
    if p['warm_shift'] == 'arc':
        res.u_nom = u_new.copy()          # シフトは次周期の冒頭で弧長基準に行う
    else:
        nxt = np.empty_like(u_new)
        nxt[:-1] = u_new[1:]
        nxt[-1] = u_new[-1]
        res.u_nom = nxt

    # 予測軌跡 (K=1・雑音なしで u_new を転がす)
    tx, ty, tpsi = x0, y0, psi0
    tv, tst = v0, steer0
    _real_r = p['steer_realization'] if p.get('steer_realization_right', -1.0) < 0.0 else p['steer_realization_right']
    traj = [(x0, y0)]
    for n in range(N):
        dt = min(p['dt_max_s'], p['arc_step_m'] / max(tv, p['arc_v_floor']))
        tgt = (_real_r if u_new[n, 0] < 0.0 else p['steer_realization']) * u_new[n, 0]
        d_st = (tgt - tst) * min(1.0, dt / tau)
        lim = p['steer_rate_rps'] * dt
        tst += max(-lim, min(lim, d_st))
        dv = max(-p['rollout_a_decel'] * dt,
                 min(p['rollout_a_accel'] * dt, u_new[n, 1] - tv))
        tv = max(0.0, tv + dv)
        tpsi += tv * math.tan(tst) / L * dt
        tx += tv * math.cos(tpsi) * dt
        ty += tv * math.sin(tpsi) * dt
        traj.append((tx, ty))
    res.traj_xy = np.asarray(traj)

    # --- 診断 (SS9): 陽性対照カウンタ ---
    room_min = float(room.min()) if np.isfinite(room).any() else float('inf')
    depth = max(0.0, p['wall_floor_m'] - room_min)
    res.diag = dict(
        n_eff=n_eff,
        room_min=room_min,
        wall_depth_m=depth,                            # 物理下限の割り込み深さ
        wall_active=int((c_wall > 0.0).sum()),         # 壁項が立った刻み数
        obs_active=int((c_obs > 0.0).sum()),           # 他車項が立った刻み数
        bound_active=int((c_bound > 0.0).sum()),       # コリドー逸脱の刻み数
        dt_capped=int((dts >= p['dt_max_s'] - 1e-12).sum()),  # 弧長刻み検証用
        j_min=Jmin,
        j_spread=float(J.max() - Jmin),
        lambda_eff=lam,
    )

    if return_details:
        res.details = dict(
            xs=xs, ys=ys, psis=psis, vs=vs, e=e_off, dpsi=dpsi, room=room,
            terms=dict(cte=c_cte, head=c_head, v=c_v, wall=c_wall,
                       obs=c_obs, bound=c_bound, dsteer=c_dsteer,
                       steer=c_steer),
            weights=w, u=u,
        )
    return res


# ---------------------------------------------------------------------
# 参照線上の障害物 (測距で見えた「壁につながっていない小さな塊」)
# ---------------------------------------------------------------------
OBS_DEFAULTS = dict(
    max_size_m=0.70,       # 塊の外接矩形の長辺がこれ以下 (壁は長くつながる)
    join_m=0.15,           # この距離以内の点は同じ塊とみなす (まばらな壁の点をつなぐ)
    min_cells=2,
    path_lat_m=0.35,       # 参照線からこの横距離以内の塊だけ
    s_min_m=0.15,          # 参照線の弧長でこの範囲
    s_max_m=2.6,
    block_lat_m=0.22,      # 塊の端が参照線からこの横距離以内なら「進路をふさぐ」
    assume_len_m=0.40,     # 奥行きが見えない塊は、この長さがあるとみなす (車体長)
    pass_gap_m=0.33,       # 横をすり抜けるのに要る空き (車幅 0.19 + 余裕 2×0.07)
    gap_search_m=0.9,
    core_lat_m=None,       # 指定すると参照線からこの横距離以内の点だけを使う (⑤狭い道)
    large_max_size_m=None,  # 指定すると、長辺がこれ以下の大きい塊も一直線でなければ残す (固まった 2 台)
    large_min_spread_m=0.05,  # 大きい塊を残す条件: 主成分の短い向きの広がり (標準偏差) がこれ以上
    drop_edge=True,        # 格子の横の縁に触れる塊を落とす (壁の一部が覗いているだけかもしれない)。
                           # 地図の壁の点を分けた格子 (98 がある) では落とさない: 角の出口で壁際に
                           # 止まった車は格子の横の縁 (±1.2 m) にかかったまま近づいてくる (✎ 2026-10-02)。
                           # 前後の縁は常に落とす (前の縁まで残すと⑤の壁のかけらを単独走行で拾った)
)


def _ref_frame(ref):
    """参照線の点・弧長・単位接線 (車体座標)。"""
    p = np.asarray(ref, dtype=np.float64)
    seg = np.diff(p, axis=0)
    L = np.hypot(seg[:, 0], seg[:, 1])
    arc = np.concatenate([[0.0], np.cumsum(L)])
    t = np.vstack([seg, seg[-1:]]) / np.maximum(1e-6, np.concatenate([L, L[-1:]]))[:, None]
    return p, arc, t


def path_obstacles(sensed, occ, x0, y0, res, ref, params=None):
    """
    局所格子から「参照線の近くにある、壁につながっていない小さな塊」を取り出す。

    sensed : (nx, ny) bool 測距で見えた障害物 (LocalGrid の OCC=100)
    occ    : (nx, ny) bool 障害物すべて (壁・進入回避領域・超音波を含む)
    返り値 : [dict(s, lat, lat_lo, lat_hi, x, y, yaw, half_len, radius,
                   blocking, gap_left, gap_right)]  s の昇順

    壁は格子の中で長くつながるので外接矩形の大きさで落とす。格子の縁に
    触れる塊は、壁の一部が覗いているだけかもしれないので落とす。
    """
    import cv2
    q = dict(OBS_DEFAULTS)
    if params:
        q.update(params)
    if sensed is None or not np.any(sensed):
        return []
    nx, ny = sensed.shape
    if q['core_lat_m'] is not None:
        # ⑤狭い道 (内法 0.68 m) では相手と両側の壁の隙間が 0.25 m しかなく、太らせると
        # 壁とつながって「長い塊 = 壁」として落ちる (9/27 夜 ゴースト A: ⑤の中で 107 周期
        # 検出 0 件 → 0.7 m で気づいて急減速し仕切りを擦った)。壁は中央から約 0.34 m に
        # あるので、中央の帯の点だけを残してから塊にする
        si, sj = np.nonzero(sensed)
        px_ = x0 + (si + 0.5) * res
        py_ = y0 + (sj + 0.5) * res
        pr, _, tg = _ref_frame(ref)
        d2 = (px_[:, None] - pr[None, :, 0]) ** 2 + (py_[:, None] - pr[None, :, 1]) ** 2
        nr = np.argmin(d2, axis=1)
        lat_c = -(px_ - pr[nr, 0]) * tg[nr, 1] + (py_ - pr[nr, 1]) * tg[nr, 0]
        keep = np.abs(lat_c) < q['core_lat_m']
        sensed = np.zeros_like(sensed, dtype=bool)
        sensed[si[keep], sj[keep]] = True
        if not np.any(sensed):
            return []
    # 壁をかすめる角度では LiDAR の点が 0.3 m おきにまばらになり、1 点ずつが
    # 「小さな塊」に見える (上の直線で実測)。太らせてからつなぎ、壁は長い塊にする
    r = int(round(q['join_m'] / res))
    joined = cv2.dilate(sensed.astype(np.uint8),
                        np.ones((2 * r + 1, 2 * r + 1), np.uint8)) if r > 0 \
        else sensed.astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(joined, connectivity=8)
    lab = np.where(sensed, lab, 0)
    p, arc, tang = _ref_frame(ref)
    out = []
    for k in range(1, n):
        # stats は画像座標: LEFT=列 (y 方向 j)、TOP=行 (x 方向 i)
        j0, i0, w, h, area = stats[k]
        if int(np.count_nonzero(lab == k)) < q['min_cells']:
            continue
        if max(w, h) * res > q['max_size_m'] + 2 * q['join_m']:
            big = q['large_max_size_m']
            if big is None or max(w, h) * res > big + 2 * q['join_m']:
                continue
            # 大きい塊は、一直線 (壁のかけら) でなく広がりがあるときだけ (固まって止まった車)。自己位置が 0.18 m 以上
            # ずれた周期は地図の壁の点が残り、仕切り板のかけら (一直線) を他車と取り違えて「後ろにつく」が出た
            bi, bj = np.nonzero(lab == k)
            pts = np.stack([bi, bj], axis=1).astype(float) * res
            if pts.shape[0] < 3:
                continue
            ev = np.linalg.eigvalsh(np.cov(pts.T))
            if math.sqrt(max(0.0, float(ev[0]))) < q['large_min_spread_m']:
                continue
        if i0 <= 0 or i0 + h >= nx:
            continue                                # 前後の縁 (遠くの壁のかけら)
        if q['drop_edge'] and (j0 <= 0 or j0 + w >= ny):
            continue                                # 横の縁
        ii, jj = np.nonzero(lab == k)
        cx = x0 + (ii + 0.5) * res
        cy = y0 + (jj + 0.5) * res
        # 各セルを参照線へ投影 (最近点)
        d2 = (cx[:, None] - p[None, :, 0]) ** 2 + (cy[:, None] - p[None, :, 1]) ** 2
        near = np.argmin(d2, axis=1)
        tx, ty = tang[near, 0], tang[near, 1]
        rx, ry = cx - p[near, 0], cy - p[near, 1]
        s = arc[near] + rx * tx + ry * ty
        lat = -rx * ty + ry * tx                    # 左が正
        if np.min(np.abs(lat)) > q['path_lat_m']:
            continue
        s_lo, s_hi = float(np.min(s)), float(np.max(s))
        if s_hi < q['s_min_m'] or s_lo > q['s_max_m']:
            continue
        lat_lo, lat_hi = float(np.min(lat)) - 0.5 * res, float(np.max(lat)) + 0.5 * res
        # 見えているのは手前の面だけのことが多い。奥行きを車体長ぶん補う
        s_hi = max(s_hi, s_lo + q['assume_len_m'])
        s_mid = 0.5 * (s_lo + s_hi)
        lat_mid = 0.5 * (lat_lo + lat_hi)
        m = int(min(len(arc) - 1, np.searchsorted(arc, s_mid)))
        yaw = math.atan2(tang[m, 1], tang[m, 0])
        bx = p[m, 0] - lat_mid * tang[m, 1]
        by = p[m, 1] + lat_mid * tang[m, 0]
        radius = max(0.05, 0.5 * (lat_hi - lat_lo))
        half_len = max(0.0, 0.5 * (s_hi - s_lo) - radius)
        blocking = (lat_lo < q['block_lat_m']) and (lat_hi > -q['block_lat_m'])
        # 横の空き: 塊の左右の端から外へ、他の障害物 (壁など) に当たるまで
        own = np.zeros_like(occ, dtype=bool)
        own[ii, jj] = True
        gaps = {}
        for side, edge in ((1, lat_hi), (-1, lat_lo)):
            g = 0.0
            step = res * 0.5
            while g < q['gap_search_m']:
                l = edge + side * (g + step)
                gx = bx + (l - lat_mid) * -tang[m, 1]
                gy = by + (l - lat_mid) * tang[m, 0]
                gi = int((gx - x0) / res)
                gj = int((gy - y0) / res)
                if gi < 0 or gi >= nx or gj < 0 or gj >= ny:
                    break
                if occ[gi, gj] and not own[gi, gj]:
                    break
                g += step
            gaps[side] = g
        out.append(dict(s=s_lo, lat=lat_mid, lat_lo=lat_lo, lat_hi=lat_hi,
                        x=bx, y=by, yaw=yaw, half_len=half_len, radius=radius,
                        blocking=bool(blocking),
                        gap_left=gaps[1], gap_right=gaps[-1]))
    out.sort(key=lambda o: o['s'])
    return out
