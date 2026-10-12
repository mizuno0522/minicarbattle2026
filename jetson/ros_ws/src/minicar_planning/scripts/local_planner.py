#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ローカル経路計画ノード。

sensor_fusion が作ったローカル占有格子 (/fusion/local_map) の上に
候補経路を引き、通れる中で一番良いものを /plan に出す。
path_follow_controller がそれを Pure Pursuit で追う。

反応制御 (lane_follow / wall_follow) との違い:
  - 「壁までの距離」ではなく「経路上の最小クリアランス」で判断するので、
    斜めに張り出した障害物や他車を、当たる前に避けられる。
  - 矢印ゲートの寄せ (⑥) や追い越しの避け側を desired_offset として
    そのまま経路の終端条件に入れられる。
  - どのセンサ由来かに依存しない。カメラが落ちても LiDAR/ToF だけで
    格子が埋まっていれば同じ計画が出る。

鮮度の扱い: 入力は受信時刻ではなく **メッセージのタイムスタンプ** で判定し、
古いものは捨てる。格子が 1 周期でも古いと、車はもう通り過ぎた壁に対して
経路を引くことになるため、ここは特に厳しく見る (max_age_map_s)。

入力: /fusion/local_map, /fusion/state, /zone_state, /behavior/gate_direction,
      /opponent_info
出力: /plan (nav_msgs/Path, base_link), /plan/status (minicar_msgs/PlanStatus)
"""

import math
import os
import sys

import numpy as np
import cv2

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from minicar_common import live_params
from rclpy.node import Node

from std_msgs.msg import Int8
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped

from minicar_msgs.msg import (PlanStatus, ZoneState, OpponentInfo, FusionState,
                              LaneInfo)
from nav_msgs.msg import Path as NavPath

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from path_search import plan_arcs, target_speed


class LocalPlanner(Node):

    def __init__(self):
        super().__init__('local_planner')

        d = self.declare_parameter
        d('rate_hz', 20.0)
        d('path_length_m', 1.3)
        d('n_curvatures', 15)
        d('max_curvature_1pm', 2.12)     # 最小回転半径 0.47m 相当 (M-05 の舵角)
        d('w_reference', 6.0)            # 参照走路からのずれの重み (主コスト)
        d('w_clearance', 1.0)
        d('w_offset', 1.2)
        d('w_curvature', 0.08)
        d('w_switch', 0.8)
        d('w_reach', 1.5)                # 途中で塞がる経路を嫌う重み
        d('min_reach_m', 0.55)           # これだけ進めない候補は不採用
        d('safety_margin_m', 0.20)
        d('min_clearance_m', 0.13)   # 車体半幅 0.11m より大きく
        d('v_max', 1.0)
        d('v_min', 0.55)
        d('ay_limit', 2.0)
        d('decel', 2.5)
        d('stop_margin_m', 0.18)
        d('tight_clearance_m', 0.28)     # これより横が狭いと減速
        d('tight_speed_floor', 0.45)     # 狭くても速度をこの割合までしか落とさない
        d('extra_ahead_m', 0.6)          # 経路が最後まで通ったときの追加見通し
        d('v_max_straight', 1.6)         # 直線での速度上限 (曲率が小さいとき)
        d('straight_curvature_th', 0.35) # これ未満の曲率を直線とみなす [1/m]
        d('health_speed_gain', 1.0)      # データ鮮度を速度に反映する強さ
        d('health_speed_floor', 0.45)    # 鮮度が悪くても速度をこの割合までに留める
        d('gate_offset_m', 0.16)          # 矢印ゲートで寄せる量
        d('overtake_offset_m', 0.26)      # 他車を避ける量
        d('narrow_curvature_scale', 0.55)  # ⑤狭い道では曲率の振り幅を絞る
        d('map_timeout_s', 0.5)
        d('max_age_map_s', 0.20)         # これより古い格子は捨てる (stamp 基準)
        d('max_age_lane_s', 0.40)
        d('max_age_route_s', 0.30)
        d('use_route_reference', True)   # 大域走路を主参照にする
        d('lane_timeout_s', 0.5)
        # 走行の主参照は測距の格子。カメラは測距が使えないときの予備。
        d('use_camera_reference', True)
        d('ref_max_lateral_m', 0.75)     # 参照抽出で左右に見る最大幅
        d('ref_min_width_m', 0.22)       # これ未満の幅なら参照として使わない
        d('shrink_steps', 3)              # 詰まったら経路長を段階的に縮める

        p = self.get_parameter
        self.rate = float(p('rate_hz').value)
        self.length = float(p('path_length_m').value)
        self.n_curv = int(p('n_curvatures').value)
        self.k_max = float(p('max_curvature_1pm').value)
        self.gate_off = float(p('gate_offset_m').value)
        self.overtake_off = float(p('overtake_offset_m').value)
        self.narrow_k_scale = float(p('narrow_curvature_scale').value)
        self.map_timeout = float(p('map_timeout_s').value)
        self.max_age_map = float(p('max_age_map_s').value)
        self.max_age_lane = float(p('max_age_lane_s').value)
        self.max_age_route = float(p('max_age_route_s').value)
        self.use_route_ref = bool(p('use_route_reference').value)
        self.n_dropped = 0
        self.lane_timeout = float(p('lane_timeout_s').value)
        self.route_timeout = float(p('lane_timeout_s').value)
        self.use_camera_ref = bool(p('use_camera_reference').value)
        self.ref_max_lateral = float(p('ref_max_lateral_m').value)
        self.ref_min_width = float(p('ref_min_width_m').value)
        self._ref_slope = 0.0
        self._ref_src = 'none'
        self.shrink_steps = int(p('shrink_steps').value)
        self.weights = {k: float(p(k).value) for k in
                        ('w_clearance', 'w_offset', 'w_curvature', 'w_switch',
                         'w_reach', 'w_reference', 'safety_margin_m',
                         'min_clearance_m', 'min_reach_m')}
        self.speed_params = {k: float(p(k).value) for k in
                             ('v_max', 'v_min', 'ay_limit', 'decel',
                              'stop_margin_m', 'tight_clearance_m',
                              'tight_speed_floor')}
        # 走行中に変えられる値 (tune.py)
        live_params.attach(self, {
            'v_max': lambda v: self.speed_params.__setitem__('v_max', v),
            'v_max_straight': lambda v: setattr(self, 'v_max_straight', v),
            'ay_limit': lambda v: self.speed_params.__setitem__('ay_limit', v),
            'decel': lambda v: self.speed_params.__setitem__('decel', v)})
        self.extra_ahead = float(p('extra_ahead_m').value)
        self.v_max_straight = float(p('v_max_straight').value)
        self.straight_curv_th = float(p('straight_curvature_th').value)
        self.health_gain = float(p('health_speed_gain').value)
        self.health_floor = float(p('health_speed_floor').value)

        self.grid = None          # (dist[m], x_min, y_min, res, nx, ny)
        self.occ = None           # 障害物マスク (参照経路の抽出に使う)
        self.t_map = 0.0
        self.zone = ZoneState.ZONE_NORMAL
        self.gate_dir = 0
        self.opponent = None
        self.fusion = None
        self.lane = None
        self.t_lane = 0.0
        self.route = None
        self.t_route = 0.0
        self.route_status = None
        self.t_route_status = 0.0
        self.prev_curvature = 0.0

        self.create_subscription(OccupancyGrid, '/fusion/local_map',
                                 self.cb_map, 1)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_subscription(Int8, '/behavior/gate_direction',
                                 self.cb_gate, 10)
        self.create_subscription(OpponentInfo, '/opponent_info', self.cb_opp, 10)
        self.create_subscription(FusionState, '/fusion/state', self.cb_fusion, 10)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(NavPath, '/route/reference', self.cb_route, 1)
        self.create_subscription(PlanStatus, '/route/status', self.cb_route_status, 10)

        self.pub_path = self.create_publisher(Path, '/plan', 1)
        self.pub_status = self.create_publisher(PlanStatus, '/plan/status', 10)

        self.create_timer(1.0 / self.rate, self.update)
        self.get_logger().info("LocalPlanner started.")

    # -----------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _accept(self, header, max_age):
        """stamp が古いメッセージは捨てる。採用したら stamp[s] を返す。"""
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        now = self._now()
        if t <= 0.0:
            return now
        if (now - t) > max_age:
            self.n_dropped += 1
            return None
        return min(t, now)

    def cb_map(self, msg: OccupancyGrid):
        t = self._accept(msg.header, self.max_age_map)
        if t is None:
            return
        w, h = msg.info.width, msg.info.height     # w=x方向, h=y方向
        data = np.asarray(msg.data, np.int8).reshape(h, w).T   # → (nx, ny)
        free = np.ones((w, h), np.uint8)
        free[data >= 50] = 0                        # 障害物セル
        pad = np.zeros((w + 2, h + 2), np.uint8)
        pad[1:-1, 1:-1] = free
        dist = cv2.distanceTransform(pad, cv2.DIST_L2, 3)[1:-1, 1:-1]
        self.grid = (dist * msg.info.resolution,
                     msg.info.origin.position.x, msg.info.origin.position.y,
                     msg.info.resolution, w, h)
        self.occ = (data >= 50)          # (nx, ny) の障害物マスク
        self.t_map = t

    def cb_zone(self, msg: ZoneState):
        self.zone = msg.zone

    def cb_gate(self, msg: Int8):
        self.gate_dir = int(msg.data)

    def cb_opp(self, msg: OpponentInfo):
        self.opponent = msg

    def cb_fusion(self, msg: FusionState):
        self.fusion = msg

    def cb_route(self, msg: NavPath):
        t = self._accept(msg.header, self.max_age_route)
        if t is None:
            return
        self.route = [(ps.pose.position.x, ps.pose.position.y)
                      for ps in msg.poses]
        self.t_route = t

    def cb_route_status(self, msg: PlanStatus):
        self.route_status = msg
        self.t_route_status = self._now()

    def cb_lane(self, msg: LaneInfo):
        t = self._accept(msg.header, self.max_age_lane)
        if t is None:
            return
        self.lane = msg
        self.t_lane = t

    # -----------------------------------------------------------------
    def clearance_at(self, x, y):
        dist, x0, y0, res, nx, ny = self.grid
        i = int((x - x0) / res)
        j = int((y - y0) / res)
        if i < 0 or i >= nx or j < 0 or j >= ny:
            return 0.0
        return float(dist[i, j])

    def _grid_reference(self, length):
        """
        測距の占有格子から走路の中心線を取り出す (走行の主参照)。

        車体前方へ一定刻みで歩きながら、その場の進行方向に対して直角に
        左右の空きを測り、中点へ寄せて進む。x 軸に沿ってスキャンする方式だと
        ヘアピン (①トンネルの八角コーナー) で正面が壁になった時点で
        参照が途切れてしまうため、曲がりに追従できるこの形にしてある。

        カメラのコリドーではなくこちらを主参照にするのは、通常走行では
        測距 (LiDAR/ToF/超音波) を主センサに置く方針のため。カメラは
        ⑥矢印・⑧駐車・他車検出・姿勢補正に使う。

        戻り値: [(x, y), ...] の中心線 (車体座標) / 取れなければ None
        """
        if self.occ is None:
            return None
        dist, x0, y0, res, nx, ny = self.grid
        step = max(res * 2.0, 0.12)
        n_steps = max(3, int(length / step))
        px, py, th = 0.0, 0.0, 0.0
        pts = []
        for _ in range(n_steps):
            px += step * math.cos(th)
            py += step * math.sin(th)
            if not self._in_grid(px, py):
                break
            # 進行方向に直角な向きへ空きを測る
            nxv, nyv = -math.sin(th), math.cos(th)
            dl = self._free_perp(px, py, nxv, nyv)
            dr = self._free_perp(px, py, -nxv, -nyv)
            if (dl + dr) < self.ref_min_width:
                break
            shift = 0.5 * (dl - dr)
            cx = px + shift * nxv
            cy = py + shift * nyv
            if not self._in_grid(cx, cy):
                break
            pts.append((cx, cy))
            # 中心へ寄せつつ、進行方向を中心線の向きへ更新する
            px, py = 0.5 * (px + cx), 0.5 * (py + cy)
            if len(pts) >= 2:
                dx = pts[-1][0] - pts[-2][0]
                dy = pts[-1][1] - pts[-2][1]
                if abs(dx) + abs(dy) > 1e-6:
                    th_new = math.atan2(dy, dx)
                    # 急に振れないよう鈍らせる (ノイズで暴れないため)
                    d = math.atan2(math.sin(th_new - th), math.cos(th_new - th))
                    th += max(-0.35, min(0.35, d))
        if len(pts) < 2:
            return None
        return pts

    def _in_grid(self, x, y):
        _, x0, y0, res, nx, ny = self.grid
        i = int((x - x0) / res)
        j = int((y - y0) / res)
        return 0 <= i < nx and 0 <= j < ny

    def _free_perp(self, x, y, ux, uy):
        """(x,y) から (ux,uy) 方向へ、障害物に当たるまでの距離 [m]。"""
        _, x0, y0, res, nx, ny = self.grid
        d = 0.0
        while d < self.ref_max_lateral:
            d += res
            i = int((x + ux * d - x0) / res)
            j = int((y + uy * d - y0) / res)
            if not (0 <= i < nx and 0 <= j < ny):
                return d
            if self.occ[i, j]:
                return d
        return self.ref_max_lateral

    def _reference(self, length):
        """
        走行の参照 (中心線)。測距の格子を主、カメラを予備にする。

        通常走行の主センサを測距 (LiDAR/ToF/超音波) に置く方針のため、
        まず格子から走路を取り、取れないときだけカメラのコリドーを使う。
        カメラは⑥矢印・⑧駐車・他車検出・姿勢補正が主用途。
        """
        # ① 大域走路 (route_guide)。「どちらへ進むべきか」はここでしか分からない。
        #    これが無いと分岐でショートカットを外したり、脱出後に逆走したまま
        #    走り続ける (実測で確認)。自己位置が怪しいときは valid=false になる。
        if (self.use_route_ref and self.route is not None
                and (self._now() - self.t_route) < self.route_timeout
                and self.route_status is not None and self.route_status.valid):
            self._ref_src = 'route'
            ref = [(x, y) for x, y in self.route
                   if 0.05 < x < length + 0.4][:12]
            if len(ref) >= 2:
                bias = self._desired_offset()
                if abs(bias) > 1e-6:
                    ref = [(x, y + bias) for x, y in ref]
                return ref
        # ② 測距の格子から抽出した走路 (ルートが無い/迷子のとき)
        ref = self._grid_reference(length)
        if ref is not None:
            self._ref_src = 'range'
        elif (self.use_camera_ref and self.lane is not None and self.lane.valid
                and (self._now() - self.t_lane) < self.lane_timeout):
            cte = self.lane.cross_track_error_m
            slope = math.tan(self.lane.heading_error_rad)
            ref = [(x, cte + slope * x)
                   for x in (0.2 * length, 0.6 * length, length)]
            self._ref_src = 'camera'
        else:
            self._ref_src = 'none'
            return None
        # 意図 (⑥矢印ゲートの寄せ / 他車回避) を参照ごと横へずらす
        bias = self._desired_offset()
        if abs(bias) > 1e-6:
            ref = [(x, y + bias) for x, y in ref]
        return ref

    def _desired_offset(self):
        """
        参照からの寄せ量 (意図)。矢印ゲートの寄せと他車回避を一元化する。

        参照経路はカメラのコリドー中心。これを入れないと、プランナは
        「見えている空間の真ん中」へ寄るだけになり、広い区間で走行ラインを
        見失う (実際、入れる前はコース中心から 0.5m ずれてトンネル入口に
        突っ込んだ)。コリドーが無効なとき (①トンネル等) は真っ直ぐを参照にし、
        その区間は BT が wall_follow に任せる。

        意図として、⑥矢印ゲートの寄せと他車回避の避け側をここで足す。
        """
        off = 0.0
        if self.gate_dir != 0:
            off += self.gate_dir * self.gate_off
        opp = self.opponent
        if opp is not None and opp.stable_detected and opp.distance_m < 1.2:
            # 相手の空いている側へ寄せる。左右の空きが同じなら左へ。
            if opp.gap_left_m >= opp.gap_right_m:
                off += self.overtake_off
            else:
                off -= self.overtake_off
        return off

    # =================================================================
    def update(self):
        status = PlanStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = 'base_link'

        if self.grid is None or (self._now() - self.t_map) > self.map_timeout:
            status.valid = False
            status.reason = 'no_map'
            self.pub_status.publish(status)
            return

        k_max = self.k_max
        if self.zone == ZoneState.ZONE_NARROW:
            k_max *= self.narrow_k_scale     # 狭い道では大きく振らない
        curvatures = list(np.linspace(-k_max, k_max, self.n_curv))
        best = None
        cands = []
        length = self.length
        for _ in range(max(1, self.shrink_steps)):
            ref = self._reference(length)
            best, cands = plan_arcs(self.clearance_at, curvatures, length,
                                    self.weights, ref, self.prev_curvature,
                                    self._desired_offset())
            if best is not None:
                break
            # 塞がっているなら、より手前までの経路で通れる道を探す
            # (ヘアピンでは短い円弧しか取れない)
            length *= 0.6
            if length < 0.35:
                break

        status.n_candidates = len(cands)
        status.n_feasible = sum(1 for c in cands if c.feasible)

        if best is None:
            status.valid = False
            status.blocked = True
            status.reason = 'blocked'
            self.pub_status.publish(status)
            self.pub_path.publish(Path(header=status.header))
            return

        self.prev_curvature = best.curvature
        # --- 速度を決める材料 ---
        # ① 経路をどこまで辿れたか (reach)。最後まで通っていれば格子の
        #    見通しぶんを足す。
        free_ahead = best.reach + (0.0 if best.reach < best.length - 1e-3
                                   else self.extra_ahead)
        # ② フュージョンが出す真っ直ぐの空き距離 (LiDAR/ToF/超音波の統合)
        if self.fusion is not None:
            free_ahead = min(free_ahead, max(self.fusion.free_ahead_m,
                                             best.reach))
        # ③ この先の曲がり。候補経路は終端で車体と平行になる形しか作れないので、
        #    経路の曲率だけ見ているとコーナー進入で減速できない。
        #    「先の曲がり」は大域走路 (route_guide) の曲率を第一に使う。
        #    地図由来なので、カメラのコリドー曲率よりも安定して先を読める。
        #    これで「直線は速く、コーナーは遅く」が区間名に頼らず決まる
        #    (区間ごとに定数を持つより、曲率で連続的に決めるほうが素直)。
        curv = abs(best.curvature)
        route_curv = None
        if (self.route_status is not None
                and (self._now() - self.t_route_status) < self.lane_timeout
                and self.route_status.valid):
            route_curv = abs(self.route_status.curvature_1pm)
            curv = max(curv, route_curv)
        elif (self.lane is not None and self.lane.valid
                and (self._now() - self.t_lane) < self.lane_timeout):
            curv = max(curv, abs(self.lane.curvature_1pm))

        # 直線 (先の曲率が小さい) では上限を上げる。コーナーは横加速度上限が
        # 自動で効くので、速度上限を 1 つにするより速く走れる。
        params = dict(self.speed_params)
        if route_curv is not None and route_curv < self.straight_curv_th:
            params['v_max'] = self.v_max_straight
        v = target_speed(curv, best.clearance, free_ahead, params)
        # データ鮮度 (QoS) を速度に反映する。センサが減っている / 更新が
        # 遅れているときは、同じ経路でも慎重に走る。
        if self.fusion is not None and self.health_gain > 0.0:
            health = max(0.0, min(1.0, self.fusion.data_health))
            f = 1.0 - self.health_gain * (1.0 - health)
            v *= max(self.health_floor, f)

        path = Path()
        path.header = status.header
        for x, y in zip(best.xs, best.ys):
            ps = PoseStamped()
            ps.header = status.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_path.publish(path)

        status.valid = True
        status.curvature_1pm = float(best.curvature)
        status.target_speed_mps = float(v)
        status.cost = float(best.cost)
        status.clearance_m = float(best.clearance)
        status.length_m = float(best.reach)
        status.lateral_offset_m = float(best.offset)
        status.reason = self._ref_src        # 参照をどこから取ったか
        self.pub_status.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
