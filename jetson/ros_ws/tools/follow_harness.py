#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
前の車に追従する「後ろにつく」処理の単体ハーネス (走行ゼロ・3 段の漏斗の段 1)。

simを起動せずに、実際の mppi_controller.MppiController._path_obstacles を
そのまま呼んで閉ループで回す。ROS (rclpy・メッセージ型・ControllerBase) だけを
仮のものに差し替えるので、試験の対象は本物のコード。局所格子の処理
(mppi_core.path_obstacles) の代わりに、前の車の位置から作った塊 1 つを返す。

場面 (自車の目標速度 v_free で走る。後ろにつく速度上限 v_follow で絞られる):
  cruise   前の車が一定の速さで走る (追い着いて後ろにつく。効率の確認)
  stop     前の車が突然止まる (ゴールで止まるゴースト・PP の詰まり = N11 追突)
  brake    前の車が減速度 a_lead で止まる
  oncoming 前から向かってくる車 (逆走した PP = N5)
  static   止まった車 + 測距ノイズ (偽の「向かってくる車」判定が出ないこと)

指標: 最小の車間 s_min [m] (接触 = s <= 0.35 m、車体前端)、接触したときの相対速度、
後ろについた後の速さ、速度の下がり幅。

  python3 tools/follow_harness.py
  python3 tools/follow_harness.py --a-dec 2.5 --seeds 8
"""

import argparse
import math
import os
import sys
import types
from unittest import mock

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
WS = os.path.normpath(os.path.join(HERE, '..'))
SCRIPTS = os.path.join(WS, 'src', 'minicar_control', 'scripts')

FRONT_END_M = 0.35          # base_link から車体前端まで (接触 = 塊までの距離がこれ以下)
CELL_M = 0.05               # 局所格子の分解能 (測距の量子化)


# ---------------------------------------------------------------------
# ROS を仮のものに差し替えて、本物のコントローラを読み込む
# ---------------------------------------------------------------------
class _Param:
    def __init__(self, v):
        self.value = v


class _FakeBase:
    """ControllerBase の代わり。パラメータの宣言・取得だけ本物と同じ形にする。"""

    OVERRIDES = {}                       # 試験から差し込む設定 (name -> value)

    def __init__(self, *a, **k):
        self._params = {}

    def declare_parameter(self, name, default=None, *a, **k):
        self._params.setdefault(name, _FakeBase.OVERRIDES.get(name, default))
        return _Param(self._params[name])

    def get_parameter(self, name):
        return _Param(self._params[name])

    def set_param(self, name, value):
        self._params[name] = value

    def get_logger(self):
        return mock.MagicMock()

    def __getattr__(self, name):          # create_publisher など。何もしない
        if name.startswith('__'):
            raise AttributeError(name)
        return mock.MagicMock()


def _install_fakes():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    msg = lambda n: type(n, (), {'__init__': lambda self, *a, **k: None})  # noqa: E731
    mod('rclpy')
    mod('minicar_common')
    mod('minicar_common.rclpy_lean')
    mod('std_msgs')
    mod('std_msgs.msg', Bool=msg('Bool'), Float32=msg('Float32'),
        Float32MultiArray=msg('Float32MultiArray'), Int8=msg('Int8'),
        String=msg('String'))
    mod('nav_msgs')
    mod('nav_msgs.msg', OccupancyGrid=msg('OccupancyGrid'), Path=msg('Path'),
        Odometry=msg('Odometry'))
    mod('geometry_msgs')
    mod('geometry_msgs.msg', PoseStamped=msg('PoseStamped'))
    mod('minicar_msgs')
    mod('minicar_msgs.msg', FusionState=msg('FusionState'),
        OpponentInfo=msg('OpponentInfo'), PlanStatus=msg('PlanStatus'),
        SurfaceState=msg('SurfaceState'), ZoneState=msg('ZoneState'))
    mod('controller_base', ControllerBase=_FakeBase, make_cmd=lambda **k: k,
        spin_controller=lambda *a, **k: None, PRIORITY_LANE_FOLLOW=50)


def load_controller():
    _install_fakes()
    sys.path.insert(0, SCRIPTS)
    import importlib
    return importlib.import_module('mppi_controller')


class RealFollow:
    """本物の _path_obstacles を 1 周期ずつ呼ぶ。"""

    def __init__(self, params=None):
        self.mc = load_controller()
        _FakeBase.OVERRIDES = dict(params or {})
        self.node = self.mc.MppiController()
        self.ref = [(0.1 * i, 0.0) for i in range(40)]      # まっすぐな参照線
        n = self.node
        n.grid_sensed = np.ones((4, 4), dtype=bool)         # None でなければよい
        n.grid_meta = (0.0, 0.0, CELL_M)
        n.zone = None
        n.speed_est = 0.0
        n._v_ref_now = 3.0
        n._dump_pose = None                                  # 回り込まない (後ろにつく専用)
        self.t = 0.0

    def step(self, t, s_meas, speed_est, v_ref=3.0):
        n = self.node
        n.speed_est = speed_est
        n._v_ref_now = v_ref
        block = None
        if s_meas is not None:
            block = dict(s=s_meas, lat=0.0, lat_lo=-0.10, lat_hi=0.10,
                         x=s_meas + 0.20, y=0.0, yaw=0.0, half_len=0.125,
                         radius=0.10, blocking=True, gap_left=0.0, gap_right=0.0)
        with mock.patch.object(self.mc.mppi_core, 'path_obstacles',
                               lambda *a, **k: [block] if block else []):
            caps, v_follow, off = n._path_obstacles(t, self.ref)
        return v_follow, n.obs_speed


# ---------------------------------------------------------------------
# プラント (自車) と場面
# ---------------------------------------------------------------------
def run(scn, follower_factory, a_dec=6.5, a_acc=2.4, tau=0.35, latency_s=0.10,
        v_free=2.5, seed=0, hz=30.0, t_end=16.0, noise_m=0.015, a_lead=None):
    rng = np.random.default_rng(seed)
    dt = 1.0 / hz
    fol = follower_factory()
    x_own, v_own = 0.0, v_free
    # 前の車 (後端の位置 x_lead, 速さ v_lead [+ は同じ向き])
    if scn == 'cruise':
        v_lead0, gap0, ev = 1.2, 3.0, None
    elif scn in ('stop', 'brake'):
        v_lead0, gap0, ev = v_free, 2.5, 7.0       # 追従が落ち着いた t=7 s で止まりはじめる
    elif scn == 'oncoming':
        v_lead0, gap0, ev = -1.5, 5.0, None
    elif scn == 'static':
        v_lead0, gap0, ev = 0.0, 4.0, None
    else:
        raise ValueError(scn)
    x_lead = gap0
    v_lead = v_lead0
    buf = [v_own] * max(1, int(round(latency_s * hz)))     # 指令の遅れ
    s_min = 1e9
    contact = None
    v_hist = []
    cmd_log = []
    onc_cycles = 0
    n = int(t_end * hz)
    for k in range(n):
        t = k * dt
        # 前の車
        if ev is not None and t >= ev:
            if scn == 'stop':
                v_lead = 0.0
            else:
                v_lead = max(0.0, v_lead - (a_lead or 4.0) * dt)
        x_lead += v_lead * dt
        # 測距 (量子化 + ノイズ)。塊が見える範囲は 0〜3 m
        s_true = x_lead - x_own
        s_meas = None
        if 0.2 < s_true < 3.0:
            s_meas = round((s_true + rng.normal(0.0, noise_m)) / CELL_M) * CELL_M
        v_follow, v_obs = fol.step(t, s_meas, v_own + rng.normal(0.0, 0.02), v_ref=v_free)
        if fol.node._onc_n >= fol.node.oncoming_confirm:
            onc_cycles += 1                       # 向かってくる車と認めた周期
        v_cmd = v_free if v_follow is None else min(v_free, max(0.0, v_follow))
        buf.append(v_cmd)
        v_in = buf.pop(0)
        # simの縦方向 (vehicle_sim.py): a = (目標速度 - v) / τ を制動の上限と
        # モーターの上限で頭打ち (τ 0.35 s・直線の全制動 約 6.5 m/s²)
        dv = max(-a_dec, min(a_acc, (v_in - v_own) / tau)) * dt
        v_own = max(0.0, v_own + dv)
        x_own += v_own * dt
        s_true = x_lead - x_own
        s_min = min(s_min, s_true)
        v_hist.append(v_own)
        if s_true <= FRONT_END_M and contact is None:
            contact = dict(t=t, rel=v_own - v_lead)
            break                              # 接触したら打ち切る (そこまでの指標を見る)
        cmd_log.append(v_obs)
    return dict(s_min=s_min, contact=contact, v_end=v_hist[-1],
                v_min=min(v_hist), v_obs_end=cmd_log[-1],
                v_mean_last3=float(np.mean(v_hist[-int(3 * hz):])),
                v_hist=v_hist, onc_cycles=onc_cycles, t_n=n)


def table(results, title):
    print(title)
    print(f"  {'場面':<22}{'接触':>8}{'最悪の相対速度':>16}{'最小車間':>10}{'終端の速さ':>12}{'逆走判定':>10}")
    for name, rs in results:
        n_c = sum(1 for r in rs if r['contact'])
        worst = max((r['contact']['rel'] for r in rs if r['contact']), default=0.0)
        smin = min(r['s_min'] for r in rs)
        vend = float(np.median([r['v_mean_last3'] for r in rs]))
        onc = sum(r['onc_cycles'] for r in rs) / max(1, sum(r['t_n'] for r in rs))
        print(f"  {name:<22}{n_c:>3}/{len(rs):<4}{worst:>14.2f}  {smin:>9.2f}{vend:>12.2f}{100 * onc:>9.1f}%")


def check(out):
    """回帰の判定。基準は 2026-10-01 の計測 (従来: 急停止・減速で 6/6 接触、向かう車 相対速度 2.7 m/s)。"""
    d = dict(out)
    bad = []
    for key in ('stop 突然止まる', 'brake 前の減速 4', 'brake 前の減速 2', 'static ノイズ'):
        n_c = sum(1 for r in d[key] if r['contact'])
        if n_c:
            bad.append(f'{key}: 接触 {n_c}/{len(d[key])}')
    for key in ('cruise 前=1.2', 'static ノイズ', 'stop 突然止まる'):
        rs = d[key]
        rate = sum(r['onc_cycles'] for r in rs) / max(1, sum(r['t_n'] for r in rs))
        if rate > 0.001:
            bad.append(f'{key}: 偽の逆走判定 {100 * rate:.2f}%')
    v = float(np.median([r['v_mean_last3'] for r in d['cruise 前=1.2']]))
    if abs(v - 1.2) > 0.1:
        bad.append(f'cruise: 前の車(1.2 m/s)について行けていない v={v:.2f}')
    rel = [r['contact']['rel'] for r in d['oncoming 向かう 1.5'] if r['contact']]
    if rel and max(rel) > 2.4:
        bad.append(f'oncoming: 衝突の相対速度 {max(rel):.2f} m/s (従来 2.7 より下がっていない)')
    for b in bad:
        print('  [FAIL]', b)
    if not bad:
        print('  [PASS] 追従ハーネスの回帰: 急停止・減速・止まった車で接触なし、偽の逆走判定なし、向かう車の衝突速度が低下')
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=6)
    ap.add_argument('--a-dec', type=float, default=6.5, help='プラントの制動の上限 [m/s²] (sim 直線の全制動 約 6.5)')
    ap.add_argument('--v-free', type=float, default=2.5)
    ap.add_argument('--check', action='store_true',
                    help='判定つき (回帰用)。急停止・減速・止まった車で接触 0、偽の逆走判定 0.1%% 未満、向かう車の衝突速度が従来より下がる、を確認して終了コードで返す')
    ap.add_argument('--param', action='append', default=[],
                    help='コントローラの設定 name=value (繰り返し可)')
    a = ap.parse_args()
    import ast
    params = {}
    for kv in a.param:
        k, v = kv.split('=', 1)
        params[k] = ast.literal_eval(v)
    fac = lambda: RealFollow(params)                       # noqa: E731
    out = []
    for name, scn, kw in (
            ('cruise 前=1.2', 'cruise', {}),
            ('stop 突然止まる', 'stop', {}),
            ('brake 前の減速 4', 'brake', dict(a_lead=4.0)),
            ('brake 前の減速 2', 'brake', dict(a_lead=2.0)),
            ('oncoming 向かう 1.5', 'oncoming', {}),
            ('static ノイズ', 'static', {})):
        rs = [run(scn, fac, a_dec=a.a_dec, v_free=a.v_free, seed=s, **kw)
              for s in range(a.seeds)]
        out.append((name, rs))
    if a.check:
        sys.exit(check(out))
    table(out, f"制動 {a.a_dec} m/s²・目標 {a.v_free} m/s・{a.seeds} seed  設定 {params or '既定'}")


if __name__ == '__main__':
    main()
