#!/usr/bin/env python3
"""実機の録画 (/scan_raw・/fusion/odom・/fusion/loc_doubt) を床フィルタに通して比べる (ROS ノードは起動しない)。
真値が無いので地図で数える:
  壁の誤消去 = 地図の壁から 0.06 m 以内の点を捨てた数 (自己位置 OK のスキャンだけ)
  走路の中の点 = 地図の走路の中の点 (床・会場の物・他の物) → 何点捨てたか
あわせて動的版が当てた pitch / roll の分布 (実機の前のめり量の初の実測) を出す。
usage: replay_floor.py BAG [BAG ...]"""
import sys, os, math, json, sqlite3, glob
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '../../src/minicar_sim/scripts'))
sys.path.insert(0, os.path.join(HERE, '../../src/minicar_fusion/scripts'))
from course import WALLS_M, default_course, raycast_multi
WSEG = default_course(use_shortcut=False, narrow_divider=True).wall_segments()
from scan_match import DistanceField
src = open(os.path.join(HERE, 'scan_floor_filter.py'), encoding='utf-8').read().split("\ndef load_map_guard")[0]
for s in ('import rclpy', 'from rclpy.node import Node', 'from rclpy.qos import qos_profile_sensor_data',
          'from sensor_msgs.msg import LaserScan', 'from std_msgs.msg import Float32MultiArray, Bool',
          'from nav_msgs.msg import Odometry'):
    src = src.replace(s, '')
ns = {}
exec(compile(src, 'sff', 'exec'), ns)
FloorModel, MapGuard = ns['FloorModel'], ns['MapGuard']

DF = DistanceField(list(WALLS_M), res=0.02)
MG = MapGuard(DF, list(WALLS_M))
H_NOW, P_NOW = 0.08, math.radians(0.93)          # 11/4 夜 実測の今の台
A_NOW = H_NOW / math.tan(P_NOW)


def local_drop(r, ang, h=0.08, pitch=0.93, roll=0.5):     # scratchpad/realcar_run/scan_tilt_filter.py と同じ式
    sl = np.tan(math.radians(pitch) * np.cos(ang) - math.radians(roll) * np.sin(ang))
    with np.errstate(divide='ignore', invalid='ignore'):
        cut = np.where(sl > 1e-6, (h - 0.03) / sl, np.inf)
        return np.isfinite(r) & (r > cut)


def scan_topic_of(bag):
    for db in glob.glob(os.path.join(bag, '*.db3')):
        c = sqlite3.connect(db)
        n = c.execute("select count(*) from messages m join topics t on m.topic_id=t.id where t.name='/scan_raw'").fetchone()[0]
        if n > 0:
            return '/scan_raw'
    return '/scan'        # 10/10 13:5x より前は /scan が生 (フィルタ前)


class SqliteReader:
    """metadata.yaml の無い bag (録画を閉じずに止めたもの) を db3 から直接読む。bag には手を加えない。"""
    def __init__(self, bag):
        self.dbs = sorted(glob.glob(os.path.join(bag, '*.db3')))
    def set_filter(self, f):
        self.topics = f
    def __iter__(self):
        for db in self.dbs:
            c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
            ids = {nm: i for i, nm in c.execute('select id,name from topics')}
            want = {ids[t]: t for t in self.topics if t in ids}
            if not want:
                continue
            q = 'select topic_id,data,timestamp from messages where topic_id in (%s) order by timestamp' % ','.join(map(str, want))
            try:
                for tid, data, ts in c.execute(q):
                    yield want[tid], data, ts
            except sqlite3.DatabaseError:      # 末尾が壊れていたらそこまで
                pass


def run(bag):
    SCAN = scan_topic_of(bag)
    try:
        rd = rosbag2_py.SequentialReader()
        rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        src_kind = 'rosbag2'
    except Exception:      # noqa: BLE001
        rd = SqliteReader(bag); src_kind = 'sqlite'
    types = {SCAN: LaserScan, '/fusion/odom': Odometry, '/fusion/loc_doubt': Bool, '/imu/pitch': Float32}
    if src_kind == 'rosbag2':
        rd.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
        def it():
            while rd.has_next():
                yield rd.read_next()
        msgs = it()
    else:
        rd.set_filter(list(types)); msgs = iter(rd)
    filt = {'動的 (今の台 a=%.2f h=0.08)' % A_NOW: FloorModel(a=A_NOW, b=0.0, h=H_NOW),
            '動的 (旧台の値 a=1.55 b=-0.66 h=0.10)': FloorModel(a=1.55, b=-0.66, h=0.10)}
    names = list(filt) + ['昨夜のローカル版 (scan_tilt_filter)', '旧版 static (a=1.45 b=-0.66)']
    st = {n: dict(wall=0, wall_drop=0, wall_drop_near=0, band=0, band_drop=0, band_drop_near=0, cont_drop=0, cont_drop_near=0, saved=0, saved_near=0, far=0, far_drop=0, far_drop_in=0, drop=0, states=np.zeros(4, int)) for n in names}
    pose, t_pose, doubt, ang, vel = None, -1e9, False, None, 0.0
    nmov = 0
    fits, ns_ok, ns_all, imu_p = [], 0, 0, None
    why = {'odom 古い/無い': 0, 'loc_doubt': 0, '自己点検で不合格': 0}
    s3 = {n: [0, 0, 1e9] for n in filt}   # 状態 3 で捨てた点・うち 3 m 以内・最短
    for topic, data, ts in msgs:
        t = ts * 1e-9
        m = deserialize_message(data, types[topic])
        if topic == '/fusion/odom':
            q = m.pose.pose.orientation
            pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))); t_pose = t
            vel = abs(m.twist.twist.linear.x)
            continue
        if topic == '/fusion/loc_doubt':
            doubt = m.data; continue
        if topic == '/imu/pitch':
            imu_p = m.data; continue
        r = np.asarray(m.ranges, float)
        if ang is None or ang.size != r.size:
            ang = m.angle_min + np.arange(r.size) * m.angle_increment
        ns_all += 1
        moving = vel > 0.3 and t - t_pose < 0.5
        nmov += moving
        near = keep = None
        if pose is None or t - t_pose >= 0.10:
            why['odom 古い/無い'] += moving
        elif doubt:
            why['loc_doubt'] += moving
        else:
            near, keep = MG.masks(r, ang, *pose)
            if near is None:
                why['自己点検で不合格'] += moving
        ts_ = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        drops = {}
        for n, fm in filt.items():
            d_, s_, g, ni = fm.step(r, ang, ts_, near, keep)
            drops[n] = d_; st[n]['states'][s_] += moving
            if not moving:
                continue
            if keep is not None and g is not None and s_ in (1, 2):     # 高さでは捨てる側なのに、地図の守りで残った点
                with np.errstate(invalid='ignore'):
                    would = np.isfinite(r) & (fm.h + g[0] * r * np.cos(ang) + g[1] * r * np.sin(ang) < fm.z_cut)
                sv = would & keep
                st[n]['saved'] += int(sv.sum()); st[n]['saved_near'] += int((sv & (r < 1.5)).sum())
            if s_ == 3 and d_.any():
                s3[n][0] += d_.sum(); s3[n][1] += (d_ & (r < 3.0)).sum(); s3[n][2] = min(s3[n][2], float(r[d_].min()))
            if n.startswith('動的 (今') and s_ == 1:
                fits.append((t, math.degrees(-g[0]), math.degrees(g[1]), ni, imu_p if imu_p is not None else np.nan))
        drops[names[2]] = local_drop(r, ang)
        with np.errstate(invalid='ignore'):
            drops[names[3]] = np.isfinite(r) & (r * np.cos(ang) > 1.45 - 0.66 * r * np.sin(ang))
        if near is None or not moving:   # 地図で数えられるのは走行中・自己位置 OK のスキャンだけ
            continue
        ns_ok += 1
        v = np.isfinite(r)
        rr = np.where(v, r, 0.0)
        with np.errstate(invalid='ignore'):
            dmap = DF.lookup(pose[0] + rr * np.cos(pose[2] + ang), pose[1] + rr * np.sin(pose[2] + ang))
        dmap = np.where(v, dmap, np.inf)
        wall = v & (dmap < 0.06)
        band = v & (dmap >= 0.06) & (dmap < 0.15)           # 地図の守り (0.06 m) の外の壁の近く: 高さの判定そのものが問われる
        rmap = raycast_multi(WSEG, pose[0], pose[1], pose[2] + ang, 8.0)
        far = v & (dmap > 0.15) & (r < rmap - 0.15)          # 地図の壁より手前 = 走路の中に立つ点 (MPPI が避ける)
        for n in names:
            d_ = drops[n]; s = st[n]
            # 壁の続き: 捨てた点の隣 (±3 本) に、残っていて 3 cm 以内で地図の壁 0.15 m 以内の点がある = 壁の一部を捨てた疑い
            kept_wall = v & ~d_ & (dmap < 0.15)
            cont = np.zeros(r.size, bool)
            for k in (1, 2, 3):
                for sh in (k, -k):
                    nb = np.roll(kept_wall, sh); rn = np.roll(rr, sh)
                    cont |= nb & (np.abs(rn - rr) < 0.03 + 0.005 * k)
            cd = d_ & cont & (dmap < 0.15)
            s['cont_drop'] += cd.sum(); s['cont_drop_near'] += (cd & (r < 1.5)).sum()
            s['band'] += band.sum(); s['band_drop'] += (d_ & band).sum(); s['band_drop_near'] += (d_ & band & (r < 1.5)).sum()
            s['wall'] += wall.sum(); s['wall_drop'] += (d_ & wall).sum(); s['wall_drop_near'] += (d_ & wall & (r < 1.5)).sum()
            s['far'] += far.sum(); s['far_drop'] += (d_ & far).sum(); s['drop'] += d_.sum()
    print(f'\n### {os.path.basename(bag.rstrip("/"))}: /scan_raw {ns_all} スキャン、自己位置 OK {ns_ok}')
    print(f'  自己位置を使えない内訳: {why}')
    for n, (a_, b_, c_) in s3.items():
        print(f'  {n} の状態 3 (地図なし・較正値) で捨てた点 {a_} (3 m 以内 {b_}、最短 {c_:.2f} m)')
    for n in names:
        s = st[n]
        print(f'  {n}: 壁の点 {s["wall"]} 中 {s["wall_drop"]} を捨てた (1.5 m 以内 {s["wall_drop_near"]}) / '
              f'走路の中の点 {s["far"]} 中 {s["far_drop"]} ({100 * s["far_drop"] / max(1, s["far"]):.1f} %) / '
              f'状態 [捨てず,当てた,保持,較正値] {s["states"].tolist() if n.startswith("動的") else "-"}')
    if fits:
        f = np.array(fits)
        print(f'  動的が当てた傾き ({len(f)} スキャン): pitch 中央 {np.median(f[:, 1]):+.2f} (5〜95% {np.percentile(f[:, 1], 5):+.2f}〜{np.percentile(f[:, 1], 95):+.2f}) deg / '
              f'roll 中央 {np.median(f[:, 2]):+.2f} ({np.percentile(f[:, 2], 5):+.2f}〜{np.percentile(f[:, 2], 95):+.2f}) deg / 当てはまり 中央 {np.median(f[:, 3]):.0f} 点')
        np.save(os.path.join(HERE, 'fits', 'fits_' + os.path.basename(bag.rstrip('/')) + '.npy'), f)
    out = dict(bag=os.path.basename(bag.rstrip('/')), scan=SCAN, src=src_kind, n=ns_all, n_moving=int(nmov), n_ok=ns_ok, why=why,
               st={n: {k: (v.tolist() if hasattr(v, 'tolist') else int(v)) for k, v in d.items()} for n, d in st.items()},
               s3={n: [int(a), int(b), float(c)] for n, (a, b, c) in s3.items()},
               fit=(dict(n=len(fits), p50=float(np.median(f[:, 1])), p5=float(np.percentile(f[:, 1], 5)), p95=float(np.percentile(f[:, 1], 95)),
                         r50=float(np.median(f[:, 2]))) if fits else None))
    json.dump(out, open(os.path.join(HERE, 'res', out['bag'] + '.json'), 'w'), ensure_ascii=False)
    return st


os.makedirs(os.path.join(HERE, 'res'), exist_ok=True); os.makedirs(os.path.join(HERE, 'fits'), exist_ok=True)
for b in sys.argv[1:]:
    try:
        run(b)
    except Exception as e:      # noqa: BLE001  壊れた bag は飛ばす
        print(f'### {b}: ★読めない ({e})')
