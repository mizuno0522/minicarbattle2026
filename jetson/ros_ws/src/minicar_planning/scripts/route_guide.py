#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
大域走路 (ルート) の参照を出すノード。

ローカルプランナは「いま見えている通路の真ん中」しか分からないので、
分岐 (②坂道ショートカット と外周) でどちらへ行くべきか判断できず、
スタック脱出で向きが変わると逆走したまま走り続けてしまう。
そこで、あらかじめ持っているコースのルート (config/route.yaml) と
自己位置 (デッドレコニング) から「この先どちらへ進むべきか」を配信する。

外部測位は使わない (レギュレーション)。自己位置は車載センサだけの
推測航法 (RPM + IMU + 地磁気 = sensor_fusion) を使う。ドリフトするので、
参照は「絶対座標の経路」ではなく **車体座標に変換した数m先までの断片**
として出し、横ズレが大きいときは自ら信頼度を落とす (lost)。

入力: /fusion/odom (無ければ /odom)
出力: /route/reference  nav_msgs/Path       車体座標の参照経路 (数m先まで)
      /route/status     minicar_msgs/PlanStatus  進捗と信頼度
        valid           … 参照が使えるか
        lateral_offset_m… ルート中心線からの横ズレ (+左)
        curvature_1pm   … この先のルート曲率
        cost            … 周回進捗 [0,1)
        clearance_m     … ルートへの距離 (大きいほど自己位置が怪しい)
        blocked         … 逆走している (ルート接線と車の向きが逆)
"""

import math
import os

import numpy as np
import yaml

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node

from nav_msgs.msg import Odometry, OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from ament_index_python.packages import get_package_share_directory

from std_msgs.msg import Int8
from minicar_msgs.msg import PlanStatus, ArrowSign, RaceStatus

from opening_select import OpeningSelect


def route_turn_curvature(waypoints, window_m=1.0, step_m=0.02):
    """弧長 window_m の間の向きの変化 / window_m の最大 (左 +・右 −) を (左の最大, 右の最大, 右の場所, 左の場所) で返す。
    点ごとの曲率は線の折れ目で跳ねる (北東の折り返しは ±0.35 m で 2.4 1/m) が、追従器は通路の中で角を丸めて回る。
    10/12 に実機で通った outer_u は窓 1 m で 1.57、北東・L2 西端で壁に当たった outer の右は 1.99"""
    r = np.asarray(waypoints, dtype=float)
    seg = np.hypot(*np.diff(r, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    s = np.arange(0.0, cum[-1], step_m)
    x = np.interp(s, cum, r[:, 0])
    y = np.interp(s, cum, r[:, 1])
    h = np.unwrap(np.arctan2(np.diff(y), np.diff(x)))
    n = max(1, int(round(window_m / step_m)))
    if len(h) <= n:
        return 0.0, 0.0, (x[0], y[0]), (x[0], y[0])
    k = (h[n:] - h[:-n]) / (n * step_m)
    il, ir = int(np.argmax(k)), int(np.argmin(k))
    return (float(k[il]), float(-k[ir]),
            (float(x[ir + n // 2]), float(y[ir + n // 2])), (float(x[il + n // 2]), float(y[il + n // 2])))


def check_route_curvature(waypoints, max_k, window_m):
    """車が回れない曲がりを含む経路なら理由の文を、回れるなら None を返す (max_k <= 0 で検査しない)"""
    if max_k <= 0.0:
        return None
    kl, kr, pr, pl = route_turn_curvature(waypoints, window_m)
    bad = []
    if kl > max_k:
        bad.append(f'左 {kl:.2f} 1/m @({pl[0]:.2f},{pl[1]:.2f})')
    if kr > max_k:
        bad.append(f'右 {kr:.2f} 1/m @({pr[0]:.2f},{pr[1]:.2f})')
    if not bad:
        return None
    return (f"弧長 {window_m:.1f} m の曲がりが車の上限 {max_k:.2f} 1/m を超える: " + '、'.join(bad))


class RouteGuide(Node):

    def __init__(self):
        super().__init__('route_guide')

        d = self.declare_parameter
        d('rate_hz', 20.0)
        d('route_file', 'route.yaml')
        d('route_name', 'shortcut')       # shortcut / outer
        d('preview_m', 2.5)               # 参照として出す前方距離
        d('far_preview_m', 0.0)           # 0 より大きければ、この長さの参照線を /route/reference_far にも出す (MPPI の line_sight 用、12/31)
        d('sample_step_m', 0.15)
        d('odom_topic', '/odom')
        d('fallback_odom_topic', '/fusion/odom')
        d('lost_distance_m', 2.5)         # ルートからこれ以上離れたら lost
        d('odom_timeout_s', 0.5)
        d('search_window_m', 2.0)     # 弧長の探索窓 (隣レーンへの吸着防止)
        d('jump_reset_m', 0.5)        # 1 回の自己位置の更新でこれ以上飛んだら全域から取り直す
        # 本線 (route_name) を外れて、もう一方のルート (外周) にしか無い区間へ入ったとき
        # (他車に押されてショートカットの入口を外した等) は、そのルートに乗り換える。
        # 本線だけだと、壁の向こうの本線へ向けて参照を出し、さまよって逆走した
        # (sim 2026-09-28: 12 s さまよい 5.3 s 逆走)。進捗 (cost) は本線の弧長に直して出す
        # (共通の区間は本線の位置、外周だけの区間は本線の対応区間へ線形に写す) ので、
        # lap_counter の周回はずれない。空で無効。
        # ★既定は無効: 本線から 0.8 m 離れたら乗り換えるので、自己位置が 0.8 m ずれるだけで誤って
        #   外周の線を追う。実機の自己位置は sim より大きくずれる (9/12 の試走: S 字・トンネルで壁を越える)。
        #   試走 (10/10〜) の rosbag で自己位置のずれを測ってから有効にする。sim は alt_route_name:=outer
        d('alt_route_name', '')
        d('alt_switch_out_m', 0.8)    # 本線からこれ以上離れ、代わりのルートの方が 0.3 m 以上近ければ乗り換え
        d('alt_switch_in_m', 0.35)    # 本線にこれ以内まで戻ったら本線へ戻る
        # ⑥矢印信号の分岐 (✎ 2026-09-28)。決勝は矢印の指示側の狭い道を通ると +0.5 周/回。
        # 本線 (shortcut) は仕切りの北側 (西へ走るときの右) を通り、左は make_route.py が書く分岐を通る。
        # 分岐の手前 arrow_window_m の間 (上の車線を看板に向かって走る間) の検出だけを使い、
        # 分岐の始まりで決めて抜けるまで固定する。看板に向かっていないとき (L1 を東へ・通り過ぎた後) の
        # 検出は誤りが多い (sim の決勝: 看板に向かう間は 39 回すべて正しく、それ以外で 12 回誤り)。
        # 窓の中の 1 フレームごとの向き (direction) の票で決める。多数決後の stable_direction は見えない
        # フレームも数に入るので、窓の中ではほとんど「不明」のままだった (sim: 13 周中 2 周取りこぼし)。
        # 1 フレームごとの向きは窓の中で一度も誤らなかった。
        # 予選 (矢印は進行方向のみ) では使わない。空で無効
        d('arrow_branch_route', 'shortcut_arrow_left')
        d('arrow_window_m', 2.0)
        d('arrow_heading_tol_rad', 0.6)   # 看板に向かっている (西向き) ときだけ。北東の角で北を向く間は誤りが出た
        # 左の分岐に乗っている間の速さの上限 [m/s] (0 で無効)。寄せの遅れを小さくして仕切りの先端を避ける
        d('arrow_branch_speed_mps', 1.8)
        d('lane_swap_hold_s', 20.0)
        # 地図の上の速度の上限 "x0,y0,x1,y1,v;..." (空で無効)。参照点が箱に入る所の上限を、
        # zone_decel で手前へ伸ばした値を PlanStatus.target_speed_mps に載せる (0 = 上限なし)。
        # sim 2026-09-27: 速い構成は④の北西の角を 1.9 m/s で抜けて南へふくらみ、⑤の仕切りの先端に向く。
        d('speed_zones', '')
        d('zone_decel', 4.0)
        # 曲がれない経路では起動しない (✎ 2026-10-29)。outer (L2 西端の右 1.99 1/m) を v 2.0 で出して北東・西端で壁に
        # 当たり続け、車が壊れかけた。0 で検査しない (sim の既定)。実機は vehicle_m05real.yaml で入れる
        # 近道の開口に止まった車がいるとき: 寄せて抜ける線 → だめなら外周へ回る (✎ 2026-12-27)。opening_outer が空で無効
        d('opening_outer', '')            # 塞がっていたときに回る線 (外周)
        d('opening_routes', '')           # 開口の中で寄せた線 (カンマ区切り、無くてもよい)
        d('opening_point', '6.86,3.3')    # 本線が開口を通る点 (地図の座標)
        d('opening_box', '5.7,2.65,8.0,4.2')   # 止まった車を探す範囲
        d('opening_need_m', 0.15)         # 車体と相手のすき間がこれ未満の線は使わない。0.10 は計算で 1/6 本当たった
        d('opening_look_m', 3.2)          # 開口のこれだけ手前から見る
        d('opening_commit_m', 0.7)        # これより近づいたら線を変えない (外周との分かれ目は開口の約 0.6 m 手前)
        d('max_route_curvature_1pm', 0.0)
        d('route_curvature_window_m', 1.0)

        p = self.get_parameter
        self.rate = float(p('rate_hz').value)
        self.preview = float(p('preview_m').value)
        self.far = float(p('far_preview_m').value)
        self.step = float(p('sample_step_m').value)
        self.lost_dist = float(p('lost_distance_m').value)
        self.timeout = float(p('odom_timeout_s').value)
        self.search_window = float(p('search_window_m').value)
        self.jump_reset = float(p('jump_reset_m').value)
        self.switch_out = float(p('alt_switch_out_m').value)
        self.switch_in = float(p('alt_switch_in_m').value)

        share = get_package_share_directory('minicar_planning')
        path = os.path.join(share, 'config', str(p('route_file').value))
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        name = str(p('route_name').value)
        if name not in data:
            raise RuntimeError(f"route '{name}' が {path} にありません")
        why = check_route_curvature(data[name]['waypoints'], float(p('max_route_curvature_1pm').value),
                                    float(p('route_curvature_window_m').value))
        if why:
            self.get_logger().fatal(f"ルート '{name}' は走れない: {why}")
            raise RuntimeError(f"route '{name}': {why}")
        self.main = self._make_track(name, data[name]['waypoints'])
        alt = str(p('alt_route_name').value)
        self.alt = None
        if alt and alt != name and alt in data:
            self.alt = self._make_track(alt, data[alt]['waypoints'])
            self.alt['map_s'] = self._map_to_main(self.alt)
        self.active = self.main
        self.total = self.main['total']
        # ⑥矢印の分岐
        self.arrow = None
        self.arrow_window = float(p('arrow_window_m').value)
        self.arrow_head_tol = float(p('arrow_heading_tol_rad').value)
        self.arrow_branch_speed = float(p('arrow_branch_speed_mps').value)
        br = str(p('arrow_branch_route').value)
        if br and br != name and br in data:
            self.arrow = self._make_track(br, data[br]['waypoints'])
            self.arrow['map_s'] = self._map_to_main(self.arrow)
            self.arrow_s0, self.arrow_s1 = self._branch_span(self.arrow)
        elif br and br != name:
            self.get_logger().warn(f"矢印の分岐 '{br}' が {path} に無い。矢印では参照線を変えない")
        self.arrow_votes = {ArrowSign.DIR_LEFT: 0, ArrowSign.DIR_RIGHT: 0}   # 窓の中の票
        self.arrow_in_window = False
        self.arrow_choice = None      # 分岐の間の決定: 'left' / 'main'
        self.arrow_stable = (0, -1e9)   # 直近の矢印確定 (向き, 時刻)。票が同数のときに使う
        self.is_final = False

        # 近道の開口
        self.op = None
        self.op_track = None              # 本線の代わりに使っている線
        out = str(p('opening_outer').value)
        if out:
            names = [n.strip() for n in str(p('opening_routes').value).split(',') if n.strip()]
            for n in names + [out]:
                if n not in data:
                    raise RuntimeError(f"opening のルート '{n}' が {path} にありません")
                why = check_route_curvature(data[n]['waypoints'], float(p('max_route_curvature_1pm').value),
                                            float(p('route_curvature_window_m').value))
                if why:
                    raise RuntimeError(f"route '{n}': {why}")
            self.op_look = float(p('opening_look_m').value)
            self.op_commit = float(p('opening_commit_m').value)
            pt = [float(v) for v in str(p('opening_point').value).split(',')]
            self.op = OpeningSelect(tuple(float(v) for v in str(p('opening_box').value).split(',')),
                                    need_m=float(p('opening_need_m').value))
            self.op_tracks = {}
            for n in [name] + names + [out]:
                tr = self.main if n == name else self._make_track(n, data[n]['waypoints'])
                if tr is not self.main:
                    tr['map_s'] = self._map_to_main(tr)
                    if tr['map_s'] is None:
                        raise RuntimeError(f"opening のルート '{n}' が本線と重ならない")
                self.op_tracks[n] = tr
                if n != out:
                    tr['s_open'] = float(tr['cum'][int(np.argmin(np.hypot(tr['route'][:, 0] - pt[0], (tr['route'][:, 1] - pt[1]) * 3.0)))])
                    self.op.add_line(n, [self._point_at(tr['s_open'] + v, tr) for v in np.arange(-1.0, 1.0, 0.1)])
            self.op_outer = out
            self.op_grid = None
            self.create_subscription(OccupancyGrid, '/fusion/local_map', self.cb_grid, 1)

        self.x = self.y = self.yaw = 0.0
        self.t_odom = 0.0
        self._primary = False
        # ★ 同じトピックを 2 回購読しない。rclpy はコールバック 1 回あたり
        #   約 1ms かかるので、86Hz の /odom を二重購読するだけで 1 コアの
        #   8.6% を捨てることになる (planning.yaml で主/予備が同じ値だった)。
        self.zones = []
        for z in str(p('speed_zones').value).split(';'):
            if z.strip():
                self.zones.append(tuple(float(v) for v in z.split(',')))
        self.zone_decel = float(p('zone_decel').value)
        odom_topic = str(p('odom_topic').value)
        fallback_topic = str(p('fallback_odom_topic').value)
        self.create_subscription(Odometry, odom_topic, self.cb_odom, 20)
        if fallback_topic and fallback_topic != odom_topic:
            self.create_subscription(Odometry, fallback_topic,
                                     self.cb_odom_fallback, 20)

        # 狭い道の入り直し (BT、✎ 2026-09-28): 前の車が止まったまま動かないとき、もう一方の車線へ
        # 乗り換える指示 (+1 = 左の分岐 / -1 = 本線 (右))。矢印の決定より優先し、予選でも効く。
        # 狭い道を抜ける (分岐の区間の後ろ) か、lane_swap_hold_s が過ぎたら解除
        self.lane_swap = 0
        self.t_lane_swap = -1e9
        self.lane_swap_hold = float(p('lane_swap_hold_s').value)
        if self.arrow is not None:
            self.create_subscription(Int8, '/route/lane_swap', self.cb_lane_swap, 10)
            self.create_subscription(ArrowSign, '/arrow_sign', self.cb_arrow, 10)
            self.create_subscription(RaceStatus, '/race_status', self.cb_race, 10)
            self.get_logger().info(
                f"矢印の分岐 '{br}': 本線の弧長 {self.arrow_s0:.2f}〜{self.arrow_s1:.2f} m、"
                f"その手前 {self.arrow_window:.1f} m の検出で決める")

        self.pub_ref = self.create_publisher(Path, '/route/reference', 1)
        self.pub_far = self.create_publisher(Path, '/route/reference_far', 1) if self.far > 0.0 else None
        self.pub_status = self.create_publisher(PlanStatus, '/route/status', 10)

        self.create_timer(1.0 / self.rate, self.update)
        self.get_logger().info(
            f"RouteGuide started (ルート='{name}' 全長 {self.total:.2f}m, "
            f"{len(self.main['route'])}点"
            + (f"、外れたときの乗り換え先 '{self.alt['name']}' {self.alt['total']:.2f}m" if self.alt else '') + ")")

    # -----------------------------------------------------------------
    @staticmethod
    def _make_track(name, waypoints):
        r = np.asarray(waypoints, dtype=float)
        seg = np.diff(r, axis=0)
        seg_len = np.hypot(seg[:, 0], seg[:, 1])
        cum = np.concatenate([[0.0], np.cumsum(seg_len)])
        return dict(name=name, route=r, seg_len=seg_len, cum=cum,
                    total=float(cum[-1]), s_prev=None)

    def _map_to_main(self, tr, near_m=0.3):
        """
        代わりのルートの各点を、本線の弧長に写す (進捗を本線の座標で出すため)。
        本線から near_m 以内の点は本線上の最寄りの弧長。それより離れた区間
        (外周だけの寄り道) は、区間の両端の本線の弧長のあいだを、代わりの
        ルートの弧長の比で線形に埋める。
        """
        m = self.main
        a, b = m['route'][:-1], m['route'][1:]
        ab = b - a
        L2 = np.maximum(1e-9, np.sum(ab * ab, axis=1))
        n = len(tr['route'])
        ms = np.full(n, np.nan)
        for j, p in enumerate(tr['route']):
            t = np.clip(((p - a) * ab).sum(axis=1) / L2, 0.0, 1.0)
            q = a + t[:, None] * ab
            d = np.hypot(q[:, 0] - p[0], q[:, 1] - p[1])
            i = int(np.argmin(d))
            if d[i] < near_m:
                ms[j] = m['cum'][i] + t[i] * m['seg_len'][i]
        ok = np.nonzero(~np.isnan(ms))[0]
        if len(ok) < 2:
            return None
        T = m['total']
        for k in range(len(ok)):
            j0, j1 = ok[k], ok[(k + 1) % len(ok)]
            gap = (j1 - j0) % n
            if gap <= 1:
                continue
            s0, s1 = ms[j0], ms[j1]
            ds = (s1 - s0) % T
            c0 = tr['cum'][j0]
            span = (tr['cum'][j1] - c0) % tr['total']
            for g in range(1, gap):
                j = (j0 + g) % n
                f = ((tr['cum'][j] - c0) % tr['total']) / max(1e-9, span)
                ms[j] = (s0 + f * ds) % T
        return ms

    # -----------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_odom(self, msg: Odometry):
        self._take(msg)
        self._primary = True

    def cb_odom_fallback(self, msg: Odometry):
        # 融合オドメトリが来ていないときだけ使う
        if (self._now() - self.t_odom) > self.timeout:
            self._take(msg)

    def _take(self, msg: Odometry):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        # 自己位置が飛んだ (sensor_fusion の再位置決め) ときは、前回の弧長の近傍に
        # 限った探索をやめて全域から取り直す。窓 (±search_window_m) のままだと
        # 飛ぶ前の誤った弧長の近くに吸着し続ける
        if math.hypot(x - self.x, y - self.y) > self.jump_reset:
            for tr in (self.main, self.alt, self.op_track):
                if tr is not None:
                    tr['s_prev'] = None
        self.x, self.y = x, y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.t_odom = self._now()

    # -----------------------------------------------------------------
    def _nearest(self, tr):
        """
        ルート上で最も近い点の (弧長, 距離, 接線方位)。

        探索は前回の弧長の近傍に限る。コースは蛇行していて隣のレーンが
        逆向きに走っているため、全域から最近傍を取ると推測航法が数十cm
        ずれただけで「隣の逆走レーン」に吸着し、逆走判定と横誤差が
        大きく化ける (実測: 逆走判定 65%)。進んだぶんだけ窓を進める。
        """
        p = np.array([self.x, self.y])
        a = tr['route'][:-1]
        b = tr['route'][1:]
        ab = b - a
        L2 = np.maximum(1e-9, np.sum(ab * ab, axis=1))
        t = np.clip(((p - a) * ab).sum(axis=1) / L2, 0.0, 1.0)
        proj = a + t[:, None] * ab
        dist = np.hypot(proj[:, 0] - self.x, proj[:, 1] - self.y)

        cum, seg_len, total = tr['cum'], tr['seg_len'], tr['total']
        if tr['s_prev'] is not None:
            # 前回位置から ±window の弧長だけを候補にする (周回をまたぐ)
            ds = np.abs(((cum[:-1] - tr['s_prev'] + total * 0.5)
                         % total) - total * 0.5)
            near = ds < self.search_window
            if np.any(near):
                masked = np.where(near, dist, np.inf)
                i = int(np.argmin(masked))
                if dist[i] < self.lost_dist * 2.0:
                    s = cum[i] + t[i] * seg_len[i]
                    tr['s_prev'] = s
                    return s, float(dist[i]), math.atan2(ab[i, 1], ab[i, 0])
        # 初回、または見失ったとき: 全域から取り直す
        i = int(np.argmin(dist))
        s = cum[i] + t[i] * seg_len[i]
        tr['s_prev'] = s
        return s, float(dist[i]), math.atan2(ab[i, 1], ab[i, 0])

    def _point_at(self, s, tr=None):
        tr = tr or self.active
        cum, seg_len, r = tr['cum'], tr['seg_len'], tr['route']
        s = s % tr['total']
        i = int(np.searchsorted(cum, s) - 1)
        i = max(0, min(i, len(seg_len) - 1))
        t = (s - cum[i]) / max(1e-9, seg_len[i])
        p = r[i] + (r[i + 1] - r[i]) * t
        return float(p[0]), float(p[1])

    # --- ⑥矢印の分岐 -----------------------------------------------
    def cb_arrow(self, msg):
        # 看板が見えているときだけ: 多数決の結果は見えなくなっても残るので、見えない間も時刻を更新すると、信号が変わる前の
        # 古い向きに従った (構成 I、票 0/0 で左へ入って外れ 2 件)
        if msg.detected and msg.stable_direction in (ArrowSign.DIR_LEFT, ArrowSign.DIR_RIGHT):
            self.arrow_stable = (int(msg.stable_direction), self._now())
        # 票は窓の中 (看板に向かって走っている間) だけ数える。窓の判定は _arrow_decide が毎周期更新する
        if (self.arrow_in_window and msg.detected
                and msg.direction in (ArrowSign.DIR_LEFT, ArrowSign.DIR_RIGHT)):
            self.arrow_votes[msg.direction] += 1

    def cb_lane_swap(self, msg):
        if msg.data in (1, -1):
            self.lane_swap = int(msg.data)
            self.t_lane_swap = self._now()
            self.get_logger().warn(
                f"狭い道の入り直し: {'左の車線 (分岐)' if msg.data > 0 else '右の車線 (本線)'} へ乗り換える")

    def cb_grid(self, msg):
        """地図の壁ではない点 (100) だけを、地図の座標にして渡す。同じ走査の作り直しは 1 回と数える"""
        m = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        if self.op_grid is not None and np.array_equal(m, self.op_grid):
            return
        self.op_grid = m
        j, i = np.nonzero(m == 100)
        r = msg.info.resolution
        px = msg.info.origin.position.x + (i + 0.5) * r
        py = msg.info.origin.position.y + (j + 0.5) * r
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.op.observe(self._now(), np.c_[self.x + px * c - py * s, self.y + px * s + py * c],
                        (self.x, self.y))

    def _opening_choose(self):
        """開口の前で線を選ぶ。本線のままなら None、代わりの線なら (ルート, 弧長, 距離, 方位)"""
        tr = self.op_track or self.main
        s, dist, psi = self._nearest(tr)
        so = self.main['s_open']
        if self.op_track is not None:
            sm = self._progress(tr, s) * self.total
            past = (sm - so + self.total * 0.5) % self.total - self.total * 0.5
            self.main['s_prev'] = sm
            if past > 0.3:                             # 開口 (か外周の寄り道) を過ぎて、本線に重なったら戻る
                sn, dn, pn = self._nearest(self.main)
                if dn < 0.15:
                    self.op_track = None
                    self.op.reset()
                    self.get_logger().info(f"開口を過ぎた: 本線 '{self.main['name']}' に戻る")
                    return None
        if tr['name'] != self.op_outer:
            rem = (tr['s_open'] - s) % tr['total']
            if self.op_commit < rem < self.op_look:
                n, gaps = self.op.choose(tr['name'])
                n = n or self.op_outer
                if n != tr['name']:
                    self.get_logger().warn(f"開口に止まった車: '{n}' へ (開口まで {rem:.1f} m、すき間 "
                                           + ' / '.join(f'{k} {v:.2f}' for k, v in gaps.items()) + ')')
                    new = self.op_tracks[n]
                    new['s_prev'] = None
                    self.op_track = None if new is self.main else new
                    if self.op_track is None:
                        return None
                    s, dist, psi = self._nearest(new)
        return None if self.op_track is None else (self.op_track, s, dist, psi)

    def cb_race(self, msg):
        self.is_final = (msg.mode == RaceStatus.MODE_FINAL)

    def _branch_span(self, tr, dev_m=0.02):
        """分岐が本線から離れている区間を、本線の弧長 (s0, s1) で返す。"""
        m = self.main
        a, b = m['route'][:-1], m['route'][1:]
        ab = b - a
        L2 = np.maximum(1e-9, np.sum(ab * ab, axis=1))
        off = []
        for j, q in enumerate(tr['route']):
            t = np.clip(((q - a) * ab).sum(axis=1) / L2, 0.0, 1.0)
            pr = a + t[:, None] * ab
            if np.hypot(pr[:, 0] - q[0], pr[:, 1] - q[1]).min() > dev_m:
                off.append(tr['map_s'][j])
        if not off:
            return 0.0, 0.0
        # 周回の継ぎ目をまたがない前提 (分岐は上の車線の途中)
        return float(min(off)), float(max(off))

    def _arrow_decide(self, s):
        """本線の弧長 s から、分岐に乗るかを決める。True なら分岐。"""
        T = self.total
        ds = (s - self.arrow_s0 + T * 0.5) % T - T * 0.5       # 分岐の始まりからの弧長 (手前が負)
        span = (self.arrow_s1 - self.arrow_s0) % T
        L, R = ArrowSign.DIR_LEFT, ArrowSign.DIR_RIGHT
        if self.lane_swap != 0:
            if self._now() - self.t_lane_swap > self.lane_swap_hold or ds > span + 1.5:
                self.lane_swap = 0                      # 抜けた / 時間切れ
            else:
                self.arrow_choice = 'left' if self.lane_swap > 0 else 'main'
                return self.arrow_choice == 'left'
        if -self.arrow_window <= ds < 0.0:
            self.arrow_choice = None
            # 分岐の始まりでの本線の向き (看板に向かう向き) に近いときだけ票を数える
            i0 = int(np.searchsorted(self.main['cum'], self.arrow_s0) - 1)
            i0 = max(0, min(i0, len(self.main['route']) - 2))
            d0 = self.main['route'][i0 + 1] - self.main['route'][i0]
            e = self.yaw - math.atan2(d0[1], d0[0])
            self.arrow_in_window = (self.is_final
                                    and abs(math.atan2(math.sin(e), math.cos(e))) < self.arrow_head_tol)
        elif 0.0 <= ds < span + 0.3:
            self.arrow_in_window = False
            if self.arrow_choice is None:
                v = self.arrow_votes
                self.arrow_choice = 'left' if v[L] > v[R] else 'main'
                sd, st = self.arrow_stable
                if self.is_final and v[L] == v[R] and sd in (L, R) and self._now() - st < 10.0:
                    # 票が同数 (前の車に看板が隠れて 0/0・1/1) なら直近の矢印確定に従う。本線に倒すと、確定が
                    # 左のままの周に右へ入って +0.5 周を取りこぼした (3 台戦 valG で判断の外れ 19 件のうち 4 件、✎ 2026-10-04)
                    self.arrow_choice = 'left' if sd == L else 'main'
                self.get_logger().info(
                    f"矢印: {'左' if self.arrow_choice == 'left' else '右 (本線)'}の狭い道へ "
                    f"(看板に向かう間の票 LEFT {v[L]} / RIGHT {v[R]})")
        else:
            self.arrow_in_window = False
            self.arrow_choice = None
            self.arrow_votes = {L: 0, R: 0}
        return self.arrow_choice == 'left'

    def _choose(self):
        """本線と代わりのルートのどちらに乗るか決め、(ルート, 弧長, 距離, 方位) を返す。"""
        if self.op is not None:
            o = self._opening_choose()
            if o is not None:
                return o
        s, dist, psi = self._nearest(self.main)
        if self.arrow is not None and self.active is self.main and self._arrow_decide(s):
            sb, db, pb = self._nearest(self.arrow)
            return self.arrow, sb, db, pb
        if self.alt is None or self.alt.get('map_s') is None:
            return self.main, s, dist, psi
        sa, da, pa = self._nearest(self.alt)
        if self.active is self.main:
            if dist > self.switch_out and da < dist - 0.3:
                self.active = self.alt
                self.get_logger().warn(
                    f"本線 '{self.main['name']}' を外れた ({dist:.2f} m): '{self.alt['name']}' に乗り換え")
        elif dist < self.switch_in:
            self.active = self.main
            self.get_logger().info(f"本線 '{self.main['name']}' に戻った")
        if self.active is self.alt:
            return self.alt, sa, da, pa
        return self.main, s, dist, psi

    def _progress(self, tr, s):
        """進捗 [0,1) を本線の弧長で。"""
        if tr is self.main:
            return (s % self.total) / self.total
        ms, cum = tr['map_s'], tr['cum']
        j = int(np.searchsorted(cum, s % tr['total']) - 1)
        j = max(0, min(j, len(ms) - 2))
        f = (s % tr['total'] - cum[j]) / max(1e-9, cum[j + 1] - cum[j])
        d = (ms[j + 1] - ms[j] + self.total * 0.5) % self.total - self.total * 0.5
        return ((ms[j] + f * d) % self.total) / self.total

    # =================================================================
    def update(self):
        st = PlanStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = 'base_link'

        if (self._now() - self.t_odom) > self.timeout:
            st.valid = False
            st.reason = 'no_odom'
            self.pub_status.publish(st)
            return

        tr, s0, dist, psi = self._choose()

        # --- 車体座標へ変換した参照経路 ---
        c, sn = math.cos(-self.yaw), math.sin(-self.yaw)
        path = Path()
        path.header = st.header
        pts = []
        n = max(2, int(self.preview / self.step))
        cap = float('inf')
        for k in range(n + 1):
            gx, gy = self._point_at(s0 + k * self.step, tr)
            for (zx0, zy0, zx1, zy1, zv) in self.zones:
                if zx0 <= gx <= zx1 and zy0 <= gy <= zy1:
                    cap = min(cap, math.sqrt(zv * zv + 2.0 * self.zone_decel * k * self.step))
            dx, dy = gx - self.x, gy - self.y
            lx = dx * c - dy * sn
            ly = dx * sn + dy * c
            pts.append((lx, ly))
            ps = PoseStamped()
            ps.header = st.header
            ps.pose.position.x = lx
            ps.pose.position.y = ly
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_ref.publish(path)
        if self.pub_far is not None:
            far = Path()
            far.header = st.header
            for k in range(int(math.ceil(self.far / self.step)) + 1):
                gx, gy = self._point_at(s0 + k * self.step, tr)
                ps = PoseStamped()
                ps.header = st.header
                ps.pose.position.x = (gx - self.x) * c - (gy - self.y) * sn
                ps.pose.position.y = (gx - self.x) * sn + (gy - self.y) * c
                ps.pose.orientation.w = 1.0
                far.poses.append(ps)
            self.pub_far.publish(far)

        # --- 状態 ---
        head_err = math.atan2(math.sin(psi - self.yaw), math.cos(psi - self.yaw))
        # 横ズレ (+左)。ルート接線の左側にいれば正
        nx, ny = -math.sin(psi), math.cos(psi)
        gx, gy = self._point_at(s0, tr)
        st.lateral_offset_m = float(-((self.x - gx) * nx + (self.y - gy) * ny))
        st.clearance_m = float(dist)
        st.cost = float(self._progress(tr, s0))
        st.blocked = bool(abs(head_err) > math.pi / 2.0)      # 逆走
        st.valid = bool(dist < self.lost_dist)
        st.reason = 'lost' if not st.valid else ('wrong_way' if st.blocked else '')
        # この先の曲率 (参照点 3 点から)
        if len(pts) >= 5:
            (x1, y1), (x2, y2), (x3, y3) = pts[0], pts[len(pts)//2], pts[-1]
            a1 = math.atan2(y2 - y1, x2 - x1)
            a2 = math.atan2(y3 - y2, x3 - x2)
            dth = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
            ds = math.hypot(x3 - x1, y3 - y1)
            st.curvature_1pm = float(dth / max(0.1, ds))
        st.length_m = float(self.preview)
        if tr is self.arrow and self.arrow_branch_speed > 0.0:
            cap = min(cap, self.arrow_branch_speed)
        st.target_speed_mps = float(cap) if math.isfinite(cap) else 0.0
        self.pub_status.publish(st)


def check_main(argv):
    """起動前の検査: route_guide.py --check <route_name> <max_k> [window_m] [route_file]。走れなければ終了コード 1"""
    import sys
    name, max_k = argv[0], float(argv[1])
    window = float(argv[2]) if len(argv) > 2 else 1.0
    fn = argv[3] if len(argv) > 3 else 'route.yaml'
    path = os.path.join(get_package_share_directory('minicar_planning'), 'config', fn)
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    if name not in data:
        print(f"ルート '{name}' が {path} に無い", file=sys.stderr)
        return 1
    kl, kr, _, _ = route_turn_curvature(data[name]['waypoints'], window)
    why = check_route_curvature(data[name]['waypoints'], max_k, window)
    if why:
        print(f"ルート '{name}' は走れない: {why}", file=sys.stderr)
        return 1
    print(f"ルート '{name}': 弧長 {window:.1f} m の曲がり 左 {kl:.2f}・右 {kr:.2f} 1/m (上限 {max_k:.2f}) OK")
    return 0


def main(args=None):
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == '--check':
        sys.exit(check_main(sys.argv[2:]))
    rclpy.init(args=args)
    node = RouteGuide()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
