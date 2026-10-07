#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vehicle_sim に 2 台レース用の相手の扱いを足した派生版 (sim_host.launch.py race_physics:=true で使う)。
元の vehicle_sim.py は変更しない (1 台構成・ベンチの挙動はそのまま)。

2 台レース (race2.sh) では 2 台がそれぞれ別ドメインの vehicle_sim で動き、相手の姿勢は
race_relay が /sim/rival_state (相手の /sim/render_state) として届けるだけで、物理は相手を知らない
(すり抜ける)。ここでは:
  - 自車と相手の車体を、壁と同じ 3 ディスク (後軸から wall_disc_offsets_m、半径 wall_disc_radius_m) で表し、
  - 重なったら押し戻しと法線衝撃・クーロン摩擦を与える (壁の _resolve_wall_contact と同じ剛体の式)。
  - 2 台は同じ質量とみなし、両方の sim が「自分のぶん」(押し戻しの半分・衝撃の半分) を受け持つ。
  - 失った速度は壁と同じく _imu_dv に積むので、/imu の加速度に衝撃が出る (車両側の衝突検知が働く)。
相手の姿勢は /sim/rival_state (race_relay で相手の /sim/render_state を中継、またはゴースト ghost_replay.py)。
足したもの (2026-09-27):
  - 車どうしの衝突 (車体に収まる 4 円、剛体の衝撃を半分ずつ。中継の遅れとヨーレートを補った相手の予測)
  - 相手の車体を LiDAR・超音波 (HC-SR04 ±15°)・ToF (VL53L0X ±12.5°) に写す (壁より手前で、ビーム高さが車体に入るとき)
  - /opponent_info を LiDAR の検出 (相手に当たった光線) から作る (真値の位置は使わない)。
    2026-09-28 から既定では出さない: 実機では Jetson の検出ノードが /scan から作るので、sim だけの近道になる。
    RIVAL_OPPONENT_INFO=1 のときだけ出す (自車速は /odom = 車両側の推定から。sim の真値は使わない)
  - 2 台の位置と距離を CSV に (環境変数 RACE_POSE_LOG)
"""
import importlib.util
import math
import os
import sys
import time

import numpy as np
import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from std_msgs.msg import Float64MultiArray

SRC = os.path.dirname(os.path.realpath(__file__))     # vehicle_sim.py と同じ場所
sys.path.insert(0, SRC)
_spec = importlib.util.spec_from_file_location('vehicle_sim_base', os.path.join(SRC, 'vehicle_sim.py'))
base = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(base)
raycast_multi = base.raycast_multi


class VehicleSimCC(base.VehicleSim):
    def __init__(self):
        super().__init__()
        self.declare_parameter('car_collision', True)
        self.declare_parameter('car_restitution', 0.2)
        self.declare_parameter('car_mu', 0.3)
        self.declare_parameter('rival_timeout_s', 0.3)
        self.declare_parameter('rival_lidar', True)          # 相手の車体を LiDAR に写す
        # 相手を LiDAR の検出として /opponent_info に出す。既定は出さない (実機では Jetson の検出ノードが /scan から作る。
        # sim が出すと sim だけの近道になる)。環境変数 RIVAL_OPPONENT_INFO=1 で出す
        self.declare_parameter('rival_opponent_info', os.environ.get('RIVAL_OPPONENT_INFO', '0') == '1')
        # 相手の車体の高さの範囲 [m]。LiDAR (lidar_height_m) や超音波・ToF (sonar/tof_height_m) のビームが
        # この範囲に入っていれば相手が写る (壁と同じ考え方)
        self.declare_parameter('rival_body_bottom_m', 0.015)
        self.declare_parameter('rival_body_top_m', 0.13)
        # 測距センサの視野 (片側の半角) [deg]。VL53L0X は全幅 25°、HC-SR04 は実効 ±15°
        self.declare_parameter('tof_half_fov_deg', 12.5)
        self.declare_parameter('sonar_half_fov_deg', 15.0)
        # /opponent_info は LiDAR の検出から作る: 相手に当たった光線が min_hits 本以上で検出、
        # stable_scans スキャン続けば stable (実機の検出器と同じ扱い)
        self.declare_parameter('rival_detect_min_hits', 3)
        self.declare_parameter('rival_detect_stable_scans', 3)
        self.declare_parameter('rival_length_m', 0.40)       # M-05 の車体 (sim_viz と同じ)
        self.declare_parameter('rival_width_m', 0.19)
        # 車どうしの衝突に使う車体の円。壁用 (wall_disc_*、前後 0.54 m の余裕込み) を使うと実際の車体
        # (0.40 m) より長く、車体が 0.1 m 以上離れていても接触になった。車体に収まる 4 円にする (M-05:
        # 後軸から -0.095〜0.305 m、幅 0.19 m → 半径 0.095、中心 0 / 0.07 / 0.14 / 0.21)
        self.declare_parameter('car_disc_radius_m', 0.095)
        self.declare_parameter('car_disc_offsets_m', [0.0, 0.07, 0.14, 0.21])
        self.declare_parameter('pose_log', os.environ.get('RACE_POSE_LOG', ''))   # 2 台の位置を CSV に (10 Hz)
        p = lambda n: self.get_parameter(n).value
        self.car_col = bool(p('car_collision'))
        self.car_e = float(p('car_restitution'))
        self.car_mu = float(p('car_mu'))
        self.rival_timeout = float(p('rival_timeout_s'))
        self.rival_lidar = bool(p('rival_lidar'))
        self.car_r = float(p('car_disc_radius_m'))
        self.car_offsets = [float(v) for v in p('car_disc_offsets_m')]
        self._pose_log = None
        if p('pose_log'):
            path = f"{p('pose_log')}_{os.environ.get('ROS_DOMAIN_ID', '0')}.csv"
            self._pose_log = open(path, 'w')
            self._pose_log.write('t,x,y,yaw,v,rx,ry,ryaw,rv,dist,gap_s\n')
            self.create_timer(0.1, self._log_pose)
        self.rival_opp_info = bool(p('rival_opponent_info'))
        self.rival_bottom = float(p('rival_body_bottom_m'))
        self.rival_top = float(p('rival_body_top_m'))
        self.tof_half = math.radians(float(p('tof_half_fov_deg')))
        self.sonar_half = math.radians(float(p('sonar_half_fov_deg')))
        self.det_min_hits = int(p('rival_detect_min_hits'))
        self.det_stable = int(p('rival_detect_stable_scans'))
        self._det_count = 0
        self._det_prev = None          # (距離, 時刻) 接近速度の見積もり用
        self._det_closing = 0.0
        self._cone = None              # publish_sensors 中だけ使う: {frame: 相手までの距離}
        vis = lambda key: self.rival_bottom <= float(self.get_parameter(f'{key}_height_m').value) <= self.rival_top
        self._rival_vis = {k: vis(k) for k in ('lidar', 'sonar', 'tof')}
        # 元の sim は spawn_opponent の仮想他車しか /opponent_info に出さない (分割構成では opponent_detector も
        # 起動しない)。2 台レースの相手を、LiDAR のスキャンで検出した結果として出す (publish_lidar の中)
        L = float(p('rival_length_m'))
        self.rival_front = self.L + (L - self.L) * 0.5          # 後軸から前端 (sim_viz と同じ置き方)
        self.rival_rear = (L - self.L) * 0.5
        self.rival_half_w = float(p('rival_width_m')) * 0.5
        # 相手はトピックごと (✎ 2026-09-28 に 3 台対応: 2 台目の相手は /sim/rival2_state)
        self.declare_parameter('rival_topics', ['/sim/rival_state', '/sim/rival2_state'])
        self._rivals = {}                  # topic → (x, y, yaw, v, 受信時刻, stamp)
        self._rival_ws = {}                # topic → 相手のヨーレートの見積もり [rad/s]
        self._car_contact = {}             # topic → 接触中か
        self._car_hits = 0
        self._last_rival_age = 0.0
        for topic in self.get_parameter('rival_topics').value:
            self.create_subscription(Float64MultiArray, topic,
                                     lambda m, t=topic: self._cb_rival(m, t), 10)
        # 相手の対地速度 (自車速 - 接近速度) の自車速は、実機の検出器と同じく /odom (車両側の推定) から取る
        self._odom_v = 0.0
        if self.rival_opp_info:
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry, '/odom', self._cb_odom_v, 10)
        self.get_logger().info(f'車どうしの衝突: 有効 (相手の姿勢 = {list(self.get_parameter("rival_topics").value)})' if self.car_col else '車どうしの衝突: 無効')
        self.get_logger().info(f'相手を LiDAR・超音波・ToF に写す: {self._rival_vis} / /opponent_info (LiDAR の検出から): {self.rival_opp_info}')

    def _cb_odom_v(self, m):
        self._odom_v = m.twist.twist.linear.x

    def _cb_rival(self, m, topic):
        d = m.data
        if len(d) < 14:
            return
        # stamp (相手の sim の壁時計。同じ PC なので自分の時計と比べられる) も持つ
        st = d[0] + d[1] * 1e-9
        # 相手のヨーレートを、続けて届いた姿勢の差から見積もる (render_state にヨーレートが無いため)
        prev = self._rivals.get(topic)
        w = self._rival_ws.get(topic, 0.0)
        if prev is not None and 1e-3 < st - prev[5] < 0.2:
            dy = math.atan2(math.sin(d[4] - prev[2]), math.cos(d[4] - prev[2]))
            w = 0.7 * w + 0.3 * dy / (st - prev[5])
        self._rival_ws[topic] = w
        self._rivals[topic] = (d[2], d[3], d[4], d[13], time.monotonic(), st)

    def _resolve_wall_contact(self, dt):
        super()._resolve_wall_contact(dt)
        if self.car_col:
            self._resolve_car_contact(dt)

    def _rival_poses(self):
        """届いている相手すべての、中継の遅れぶん進めた姿勢 {topic: (x, y, yaw, v)}。"""
        out = {}
        for topic in list(self._rivals):
            pose = self._pose_of(topic)
            if pose is not None:
                out[topic] = pose
        return out

    def _rival_pose(self):
        """一番近い相手の姿勢 (記録と /opponent_info 用)。いなければ None。"""
        poses = list(self._rival_poses().values())
        if not poses:
            return None
        return min(poses, key=lambda p: math.hypot(p[0] - self.x, p[1] - self.y))

    def _pose_of(self, topic):
        """中継の遅れぶん進めた相手の姿勢 (x, y, yaw, v)。古ければ None。"""
        r = self._rivals.get(topic)
        if r is None or time.monotonic() - r[4] > self.rival_timeout:
            return None
        rx, ry, ryaw, rv = r[0], r[1], r[2], r[3]
        # 中継の遅れぶん相手を進める (遅れたままだと、後ろの車だけが前の車を実際より近くに見て
        # 片側だけが接触を検知する。2026-09-27 の確認レースで青 6 回・黄 1 回と食い違った)
        age = time.time() - r[5]
        age = min(max(age, 0.0), self.rival_timeout)
        # 旋回中は向きも変わるので、ヨーレート一定の円弧で進める (直線近似だとヘアピンで片側だけ外れた)
        w = self._rival_ws.get(topic, 0.0)
        if abs(w) > 1e-3:
            ny = ryaw + w * age
            rx += rv / w * (math.sin(ny) - math.sin(ryaw))
            ry += rv / w * (-math.cos(ny) + math.cos(ryaw))
            ryaw = ny
        else:
            rx += rv * math.cos(ryaw) * age
            ry += rv * math.sin(ryaw) * age
        self._last_rival_age = age
        return rx, ry, ryaw, rv

    def _log_pose(self):
        pose = self._rival_pose()          # 一番近い相手
        t = time.time()
        if pose is None:
            self._pose_log.write(f'{t:.3f},{self.x:.3f},{self.y:.3f},{self.yaw:.3f},{self.v:.3f},,,,,,\n')
        else:
            rx, ry, ryaw, rv = pose
            total = self.course.total_length
            gap = (self.course.nearest(rx, ry)[0] - self.course.nearest(self.x, self.y)[0]) % total
            if gap > total / 2.0:
                gap -= total
            d = math.hypot(rx - self.x, ry - self.y)
            self._pose_log.write(f'{t:.3f},{self.x:.3f},{self.y:.3f},{self.yaw:.3f},{self.v:.3f},'
                                 f'{rx:.3f},{ry:.3f},{ryaw:.3f},{rv:.3f},{d:.3f},{gap:.3f}\n')
        self._pose_log.flush()

    def _rival_segments(self):
        """相手全員の車体の 4 辺 (線分) と、一番近い相手の姿勢。"""
        poses = list(self._rival_poses().values())
        if not poses:
            return None, None
        f, b, hw = self.rival_front, self.rival_rear, self.rival_half_w
        pts = [(f, hw), (f, -hw), (-b, -hw), (-b, hw)]
        segs = []
        for rx, ry, ryaw, rv in poses:
            c, s = math.cos(ryaw), math.sin(ryaw)
            P = [(rx + c * u - s * v, ry + s * u + c * v) for u, v in pts]
            segs += [[*P[i], *P[(i + 1) % 4]] for i in range(4)]
        near = min(poses, key=lambda p: math.hypot(p[0] - self.x, p[1] - self.y))
        return np.array(segs, float), near

    def publish_lidar(self):
        """相手の車体 (四角形) も LiDAR に写し、当たった光線から /opponent_info を作る。
        元の sim は壁しか写さず、相手を障害物として見られなかった。計算の間だけ壁の線分に車体の 4 辺を足す。"""
        base = self.segs
        extra, pose = self._rival_segments() if (self.rival_lidar and self._rival_vis['lidar']) else (None, None)
        hits = None
        if extra is not None:
            allsegs = np.vstack([np.asarray(base, float), extra])
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            sx = self.x + self.lidar_mx * c - self.lidar_my * s
            sy = self.y + self.lidar_mx * s + self.lidar_my * c
            ang = self.yaw + self.lidar_myaw + self.lidar_angles
            r_all = raycast_multi(allsegs, sx, sy, ang, self.lidar_max)
            r_wall = None
            if self.rival_opp_info or self.black_area is not None:
                # 壁だけの距離は /opponent_info (既定で無効) と黒シートの模擬のときだけ要る
                r_wall = raycast_multi(base, sx, sy, ang, self.lidar_max)
                self._lidar_walls_pre = r_wall
            if self.rival_opp_info:
                m = (r_all < r_wall - 1e-4) & (r_all >= self.lidar_min)   # 壁より手前で相手に当たった光線
                hits = (self.lidar_angles[m], r_all[m])
            self.segs = allsegs
            self._lidar_ranges_pre = r_all      # 元の publish_lidar で同じ計算をもう一度しない
        try:
            super().publish_lidar()
        finally:
            self.segs = base
            self._lidar_ranges_pre = None
            self._lidar_walls_pre = None
        if self.rival_opp_info:
            self._publish_detected_opponent(hits, pose)

    def _publish_detected_opponent(self, hits, pose):
        """LiDAR の光線が相手に当たった点から /opponent_info を作る (真値の距離・位置は使わない)。"""
        from minicar_msgs.msg import OpponentInfo
        m = OpponentInfo()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        now = time.time()
        pts = None
        if hits is not None and len(hits[0]) >= self.det_min_hits:
            a, r = hits
            px = self.lidar_mx + r * np.cos(a)
            py = self.lidar_my + r * np.sin(a)
            front = px > 0.0                         # 前方の相手だけ (元の検出器も前方カメラ)
            if np.count_nonzero(front) >= self.det_min_hits:
                pts = (px[front], py[front], r[front])
        if pts is None:
            self._det_count = 0
            self._det_prev = None
            m.detected = False
            m.stable_detected = False
            self.pub_opp.publish(m)
            return
        px, py, r = pts
        dist = float(np.min(r))
        lx, ly = float(np.mean(px)), float(np.mean(py))
        width = float(max(0.10, np.max(py) - np.min(py)))
        # 接近速度 = 距離の減り方 (一次遅れで平滑化)。真値の相手速度は使わない
        if self._det_prev is not None and 1e-3 < now - self._det_prev[1] < 0.5:
            rate = -(dist - self._det_prev[0]) / (now - self._det_prev[1])
            self._det_closing = 0.6 * self._det_closing + 0.4 * rate
        self._det_prev = (dist, now)
        self._det_count += 1
        half = self.course.half
        m.detected = True
        m.stable_detected = self._det_count >= self.det_stable
        m.stable_count = int(min(self._det_count, 255))
        m.confidence = float(min(1.0, len(px) / 10.0))
        m.distance_m = dist
        m.bearing_rad = float(math.atan2(ly, max(0.05, lx)))
        m.lateral_offset_m = ly
        m.opponent_width_m = width
        m.gap_left_m = float(max(0.0, (half - ly) - width / 2.0))
        m.gap_right_m = float(max(0.0, (half + ly) - width / 2.0))
        m.closing_speed_mps = float(self._det_closing)
        m.rel_speed_mps = float(self._odom_v - self._det_closing)   # 真値の自車速 self.v は使わない
        if ly > 0.06:
            m.rel_position = OpponentInfo.RELPOS_LEFT
        elif ly < -0.06:
            m.rel_position = OpponentInfo.RELPOS_RIGHT
        else:
            m.rel_position = OpponentInfo.RELPOS_AHEAD
        self.pub_opp.publish(m)

    def _cone_to_rival(self, extra, base, rel_angle, half_fov, max_r):
        """センサの視野 (中心 rel_angle ± half_fov) で、壁より手前にある相手の車体までの最短距離。無ければ inf。"""
        ang = self.yaw + rel_angle + np.linspace(-half_fov, half_fov, 11)
        allsegs = np.vstack([np.asarray(base, float), extra])
        r_all = raycast_multi(allsegs, self.x, self.y, ang, max_r)
        r_wall = raycast_multi(base, self.x, self.y, ang, max_r)
        m = r_all < r_wall - 1e-4
        return float(np.min(r_all[m])) if np.any(m) else float('inf')

    def publish_sensors(self):
        """後方超音波 (と LiDAR 無し構成の前方超音波・ToF) に相手を写す。仕様の視野 (VL53L0X ±12.5°、
        HC-SR04 ±15°) の中に、壁より手前で相手の車体があればその距離を返す。"""
        self._cone = None
        extra, _ = self._rival_segments()
        if extra is not None:
            base = self.segs
            cone = {}
            if self._rival_vis['sonar']:
                cone['sonar_rear'] = self._cone_to_rival(extra, base, math.pi, self.sonar_half, self.rear_sonar_max)
            if self._rival_vis['tof'] and getattr(self, 'rear_diag', False):
                for fr, side in (('tof_rl', 1), ('tof_rr', -1)):
                    cone[fr] = self._cone_to_rival(extra, base, math.pi - side * self.rear_diag_ang,
                                                   self.tof_half, self.rear_diag_max)
                if not self.use_lidar:
                    cone['sonar_front'] = self._cone_to_rival(extra, base, 0.0, self.sonar_half, 4.0)
            if self._rival_vis['tof'] and not self.use_lidar:
                for fr, a, mx in (('tof_left', math.pi / 2, 1.3), ('tof_right', -math.pi / 2, 1.3),
                                  ('tof_fl', math.pi / 4, 2.0), ('tof_fr', -math.pi / 4, 2.0)):
                    cone[fr] = self._cone_to_rival(extra, base, a, self.tof_half, mx)
            self._cone = cone
        try:
            super().publish_sensors()
        finally:
            self._cone = None

    def _pub_range(self, pub, stamp, frame, value, max_r, *args, **kw):
        if self._cone is not None and frame in self._cone:
            value = min(value, self._cone[frame])
        return super()._pub_range(pub, stamp, frame, value, max_r, *args, **kw)

    def _resolve_car_contact(self, dt):
        for topic, pose in self._rival_poses().items():
            self._resolve_contact_one(topic, pose)
        for topic in self._rivals:
            if topic not in self._rival_poses():
                self._car_contact[topic] = False

    def _resolve_contact_one(self, topic, pose):
        rx, ry, ryaw, rv = pose
        R2 = 2.0 * self.car_r
        offs = self.car_offsets
        rc, rs = math.cos(ryaw), math.sin(ryaw)
        rpx = np.array([rx + rc * d for d in offs])
        rpy = np.array([ry + rs * d for d in offs])

        def contacts():
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            out = []
            for k, d in enumerate(offs):
                px, py = self.x + c * d, self.y + s * d
                ex, ey = px - rpx, py - rpy
                dist = np.hypot(ex, ey)
                j = int(np.argmin(dist))
                pen = R2 - float(dist[j])
                if pen > 0.0:
                    nrm = max(1e-9, float(dist[j]))
                    out.append((k, d, float(ex[j]) / nrm, float(ey[j]) / nrm, pen))
            return out

        cs = contacts()
        if not cs:
            self._car_contact[topic] = False
            return
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        v0, vy0 = self.v, self.vy
        k_i = max(1e-6, (self.veh_len ** 2 + (2.0 * self.half_w) ** 2) / 12.0)
        x_cg = self.L * self.drive_load
        w = self.yaw_rate
        vbx, vby = v0 * c - vy0 * s, v0 * s + vy0 * c
        rcx, rcy = x_cg * c, x_cg * s
        vcx, vcy = vbx - w * rcy, vby + w * rcx
        vrx, vry = rv * rc, rv * rs                  # 相手の速度 (後軸基準の縦速度で近似)
        vn_first = 0.0
        for _ in range(3):
            for k, d, n_x, n_y, pen in cs:
                # 押し戻しは半分ずつ (相手の sim が残り半分を受け持つ)
                self.x += n_x * pen * 0.5
                self.y += n_y * pen * 0.5
                p_x, p_y = self.x + c * d, self.y + s * d
                rxx, ryy = p_x - (self.x + rcx), p_y - (self.y + rcy)
                vpx, vpy = vcx - w * ryy - vrx, vcy + w * rxx - vry
                vn = vpx * n_x + vpy * n_y
                if vn < 0.0:
                    if vn_first == 0.0:
                        vn_first = vn
                    rn = rxx * n_y - ryy * n_x
                    jn = -0.5 * (1.0 + self.car_e) * vn / (1.0 + self.wall_couple * rn * rn / k_i)
                    vcx += jn * n_x
                    vcy += jn * n_y
                    w += self.wall_couple * rn * jn / k_i
                    t_x, t_y = -n_y, n_x
                    vpx, vpy = vcx - w * ryy - vrx, vcy + w * rxx - vry
                    vt = vpx * t_x + vpy * t_y
                    rt = rxx * t_y - ryy * t_x
                    jt = -0.5 * vt / (1.0 + self.wall_couple * rt * rt / k_i)
                    jt = max(-self.car_mu * jn, min(self.car_mu * jn, jt))
                    vcx += jt * t_x
                    vcy += jt * t_y
                    w += self.wall_couple * rt * jt / k_i
            cs = contacts()
            if not cs:
                break
        vbx, vby = vcx + w * rcy, vcy - w * rcx
        self.v = vbx * c + vby * s
        self.vy = -vbx * s + vby * c
        self._wall_w += w - self.yaw_rate
        self.yaw_rate = w
        self._imu_dv[0] += self.v - v0
        self._imu_dv[1] += self.vy - vy0
        if not self._car_contact.get(topic, False):
            self._car_contact[topic] = True
            if vn_first < -0.05:          # 触れて止まっているだけ (相対速度ほぼ 0) は数えない
                self._car_hits += 1
                self.get_logger().info(
                    f"車両接触 #{self._car_hits}: 相対法線速度 {-vn_first:.2f} m/s, v={v0:.2f} → {self.v:.2f} m/s"
                    f" (自車 x={self.x:.2f}, y={self.y:.2f} / 相手 x={rx:.2f}, y={ry:.2f}, 予測 {self._last_rival_age*1000:.0f} ms)")


def main():
    # prefix として起動されるので、argv[1] (元の vehicle_sim.py のパス) は捨てて --ros-args 以降を渡す
    args = sys.argv[1:]
    if args and not args[0].startswith('--'):
        args = args[1:]
    rclpy.init(args=args)
    node = VehicleSimCC()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
