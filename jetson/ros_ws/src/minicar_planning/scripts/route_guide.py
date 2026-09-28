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
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from ament_index_python.packages import get_package_share_directory

from minicar_msgs.msg import PlanStatus


class RouteGuide(Node):

    def __init__(self):
        super().__init__('route_guide')

        d = self.declare_parameter
        d('rate_hz', 20.0)
        d('route_file', 'route.yaml')
        d('route_name', 'shortcut')       # shortcut / outer
        d('preview_m', 2.5)               # 参照として出す前方距離
        d('sample_step_m', 0.15)
        d('odom_topic', '/odom')
        d('fallback_odom_topic', '/fusion/odom')
        d('lost_distance_m', 2.5)         # ルートからこれ以上離れたら lost
        d('odom_timeout_s', 0.5)
        d('search_window_m', 2.0)     # 弧長の探索窓 (隣レーンへの吸着防止)
        d('jump_reset_m', 0.5)        # 1 回の自己位置の更新でこれ以上飛んだら全域から取り直す
        # 地図の上の速度の上限 "x0,y0,x1,y1,v;..." (空で無効)。参照点が箱に入る所の上限を、
        # zone_decel で手前へ伸ばした値を PlanStatus.target_speed_mps に載せる (0 = 上限なし)。
        # sim 2026-09-27: 速い構成は④の北西の角を 1.9 m/s で抜けて南へふくらみ、⑤の仕切りの先端に向く。
        d('speed_zones', '')
        d('zone_decel', 4.0)

        p = self.get_parameter
        self.rate = float(p('rate_hz').value)
        self.preview = float(p('preview_m').value)
        self.step = float(p('sample_step_m').value)
        self.lost_dist = float(p('lost_distance_m').value)
        self.timeout = float(p('odom_timeout_s').value)
        self.search_window = float(p('search_window_m').value)
        self.jump_reset = float(p('jump_reset_m').value)
        self.s_prev = None

        share = get_package_share_directory('minicar_planning')
        path = os.path.join(share, 'config', str(p('route_file').value))
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        name = str(p('route_name').value)
        if name not in data:
            raise RuntimeError(f"route '{name}' が {path} にありません")
        self.route = np.asarray(data[name]['waypoints'], dtype=float)
        seg = np.diff(self.route, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.total = float(self.cum[-1])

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

        self.pub_ref = self.create_publisher(Path, '/route/reference', 1)
        self.pub_status = self.create_publisher(PlanStatus, '/route/status', 10)

        self.create_timer(1.0 / self.rate, self.update)
        self.get_logger().info(
            f"RouteGuide started (ルート='{name}' 全長 {self.total:.2f}m, "
            f"{len(self.route)}点)")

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
        if (self.s_prev is not None
                and math.hypot(x - self.x, y - self.y) > self.jump_reset):
            self.s_prev = None
        self.x, self.y = x, y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.t_odom = self._now()

    # -----------------------------------------------------------------
    def _nearest(self):
        """
        ルート上で最も近い点の (弧長, 距離, 接線方位)。

        探索は前回の弧長の近傍に限る。コースは蛇行していて隣のレーンが
        逆向きに走っているため、全域から最近傍を取ると推測航法が数十cm
        ずれただけで「隣の逆走レーン」に吸着し、逆走判定と横誤差が
        大きく化ける (実測: 逆走判定 65%)。進んだぶんだけ窓を進める。
        """
        p = np.array([self.x, self.y])
        a = self.route[:-1]
        b = self.route[1:]
        ab = b - a
        L2 = np.maximum(1e-9, np.sum(ab * ab, axis=1))
        t = np.clip(((p - a) * ab).sum(axis=1) / L2, 0.0, 1.0)
        proj = a + t[:, None] * ab
        dist = np.hypot(proj[:, 0] - self.x, proj[:, 1] - self.y)

        if self.s_prev is not None:
            # 前回位置から ±window の弧長だけを候補にする (周回をまたぐ)
            ds = np.abs(((self.cum[:-1] - self.s_prev + self.total * 0.5)
                         % self.total) - self.total * 0.5)
            near = ds < self.search_window
            if np.any(near):
                masked = np.where(near, dist, np.inf)
                i = int(np.argmin(masked))
                if dist[i] < self.lost_dist * 2.0:
                    s = self.cum[i] + t[i] * self.seg_len[i]
                    self.s_prev = s
                    return s, float(dist[i]), math.atan2(ab[i, 1], ab[i, 0])
        # 初回、または見失ったとき: 全域から取り直す
        i = int(np.argmin(dist))
        s = self.cum[i] + t[i] * self.seg_len[i]
        self.s_prev = s
        return s, float(dist[i]), math.atan2(ab[i, 1], ab[i, 0])

    def _point_at(self, s):
        s = s % self.total
        i = int(np.searchsorted(self.cum, s) - 1)
        i = max(0, min(i, len(self.seg_len) - 1))
        t = (s - self.cum[i]) / max(1e-9, self.seg_len[i])
        p = self.route[i] + (self.route[i + 1] - self.route[i]) * t
        return float(p[0]), float(p[1])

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

        s0, dist, psi = self._nearest()

        # --- 車体座標へ変換した参照経路 ---
        c, sn = math.cos(-self.yaw), math.sin(-self.yaw)
        path = Path()
        path.header = st.header
        pts = []
        n = max(2, int(self.preview / self.step))
        cap = float('inf')
        for k in range(n + 1):
            gx, gy = self._point_at(s0 + k * self.step)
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

        # --- 状態 ---
        head_err = math.atan2(math.sin(psi - self.yaw), math.cos(psi - self.yaw))
        # 横ズレ (+左)。ルート接線の左側にいれば正
        nx, ny = -math.sin(psi), math.cos(psi)
        gx, gy = self._point_at(s0)
        st.lateral_offset_m = float(-((self.x - gx) * nx + (self.y - gy) * ny))
        st.clearance_m = float(dist)
        st.cost = float((s0 % self.total) / self.total)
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
        st.target_speed_mps = float(cap) if math.isfinite(cap) else 0.0
        self.pub_status.publish(st)


def main(args=None):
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
