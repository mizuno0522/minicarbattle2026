#!/usr/bin/env python3
"""sim の 2 本 (修正前・修正後) の 2 周目を、設計記録の 10/12 の速度マップと同じ形の HTML の塊にする (2026-11-07)。
usage: speedmap_block.py <前の tag> <後の tag> <out.html>   色は 0〜4 m/s (同じ目盛り)、位置と速さは sim の真値"""
import sys, json, math, sqlite3, glob, numpy as np, yaml
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
D = '/home/jetson/ros_ws/scratchpad/sim_real1012'
BG = open('/home/jetson/minicarbattle2026/jetson/ros_ws/tools/speedmap/course_bg.svgfrag').read()
R = yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))
def route(n):
    r = R[n] if n in R else R['routes'][n]; w = r['waypoints'] if isinstance(r, dict) else r
    return np.array(w, float)[:, :2]
RT = {}
def rt(n):
    if n not in RT:
        P = route(n); RT[n] = (P, np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))]))
    return RT[n]
STOPS = [(0, '#2f6fe0'), (.167, '#2a9fd6'), (.333, '#4fb07a'), (.5, '#e3b81c'), (.667, '#f08a24'), (.833, '#e04a26'), (1, '#c2161b')]
def col(v):
    f = max(0, min(1, v / 4.0))
    for (a, ca), (b, cb) in zip(STOPS, STOPS[1:]):
        if f <= b:
            u = (f - a) / (b - a); h = lambda c: [int(c[i:i + 2], 16) for i in (1, 3, 5)]
            A, B = h(ca), h(cb); return '#%02x%02x%02x' % tuple(round(A[i] + (B[i] - A[i]) * u) for i in range(3))
X = lambda x: 100 * x; Y = lambda y: 610 - 100 * y
def lap2(tag, rn):
    P, S = rt(rn)
    db = sqlite3.connect(glob.glob(f'{D}/bag_{tag}/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    a = np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y))
                  for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/sim/odom_truth'],))
                  for m in [deserialize_message(d, Odometry)]])
    s = np.array([S[np.argmin((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2)] for _, x, y, _ in a])
    wr = np.where(np.diff(s) < -20)[0]; a = a[wr[0] + 1:wr[1] + 2]
    out = [a[0]]
    for p in a[1:]:
        if math.hypot(p[1] - out[-1][1], p[2] - out[-1][2]) >= 0.06: out.append(p)
    res = json.load(open(f'{D}/res_{tag}.json')); lt = res['lap_times']; laps = [lt[0]] + [b - a for a, b in zip(lt, lt[1:])]
    return np.array(out), laps, res
def svg(a, label, rn):
    P, _ = rt(rn)
    ref = ' '.join(f'{X(x):.1f},{Y(y):.1f}' for x, y in P)
    seg = ''.join(f'<line x1="{X(p[1]):.1f}" y1="{Y(p[2]):.1f}" x2="{X(q[1]):.1f}" y2="{Y(q[2]):.1f}" stroke="{col((p[3] + q[3]) / 2)}"/>'
                  for p, q in zip(a, a[1:]))
    return (f'<svg class="dg" viewBox="-20 -20 1070 650" role="img" aria-label="{label}">{BG}'
            f'<polygon class="dgone" style="stroke-width:1.6" points="{ref}"/><g fill="none" stroke-width="6" stroke-linecap="round">{seg}</g></svg>')
R0N = sys.argv[4] if len(sys.argv) > 4 else 'outer_u'; R1N = sys.argv[5] if len(sys.argv) > 5 else 'outer_u'
(a0, l0, r0), (a1, l1, r1) = lap2(sys.argv[1], R0N), lap2(sys.argv[2], R1N)
aeb0 = open(f'{D}/launch_{sys.argv[1]}.log').read().count('強制ブレーキ'); aeb1 = open(f'{D}/launch_{sys.argv[2]}.log').read().count('強制ブレーキ')
legend = open('/tmp/claude-1000/-home-jetson-ros-ws/210b50c5-ddf3-42f0-8d06-4d40a2d20d6a/scratchpad/legend.svg').read()
blk = f'''  <div class="block">
    <h2 class="sec">✎ 2026-11-07 sim — 現時点の最速版（段 3・v_max 3.0）の速度マップ：速度制御の見込みと融合を直す前と後</h2>
    <p class="lede">実機に合わせた sim（LiDAR 前下がり 0.7 度）の 3 周のうち <b>2 周目</b>。Before は 11/7 夜の直す前（車 12×(thr−0.045)・見込み 10×(thr−0.075)・<code>outer_u</code>）、After は今夜の最終構成（車・見込み・見積もりを実機の定常 12×(thr−0.060) に、<code>outer_u2</code>、植木算・通路の判定・傾きフィルタ・強制ブレーキの直し・減速の見込み）。位置と速さは sim の真値で、色の目盛りは 10/12 の図と同じ（0〜4 m/s）。破線は参照線。直したものは現在地 #123。⚠️ sim のみ・実機は未走行。</p>
    <figure>
      {legend}
      <div class="split">
        <div>
          <h4>Before ── 直す前（<code>{R0N}</code>、3 周 {r0['total_time_s']:.1f} s のうち 2 周目 <b>{l0[1]:.2f} s</b>）</h4>
          {svg(a0, '直す前の 2 周目の走行軌跡', R0N)}
          <p class="barnote">最高 {a0[:,3].max():.2f} m/s・平均 {a0[:,3].mean():.2f} m/s。周 {' / '.join(f'{x:.2f}' for x in l0)} s</p>
        </div>
        <div>
          <h4>After ── 直した後（<code>{R1N}</code>、3 周 {r1['total_time_s']:.1f} s のうち 2 周目 <b>{l1[1]:.2f} s</b>）</h4>
          {svg(a1, '直した後の 2 周目の走行軌跡', R1N)}
          <p class="barnote">最高 {a1[:,3].max():.2f} m/s・平均 {a1[:,3].mean():.2f} m/s。周 {' / '.join(f'{x:.2f}' for x in l1)} s</p>
        </div>
      </div>
      <figcaption><b>同じ v_max 3.0。</b>直す前：強制ブレーキ {aeb0} 回・救済 {r0['rescues']}・壁 {r0['wall_hits']}。直した後：強制ブレーキ {aeb1} 回・救済 {r1['rescues']}・壁 {r1['wall_hits']}。直す前は速度制御の見込みが車の式とずれて目標より速く出ており、融合の位置もずれて止まれる速さの判定が早く立っていた（なぜなぜ表）。</figcaption>
    </figure>
  </div>
'''
open(sys.argv[3], 'w').write(blk); print('ok', l0, l1)
