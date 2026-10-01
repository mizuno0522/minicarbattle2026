#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
記録した相手の走り (race2_pose_<domain>.csv の自車列 t,x,y,yaw,v) を /sim/rival_state として再生する「ゴースト」。
2 台レースの相手を、毎回同じ走りで出したいとき (MPPI の修正を同じ条件で比べる) に使う。相手の走行スタックは要らない。
  ROS_DOMAIN_ID=81 python3 ghost_replay.py yellow_mppi_safe_line3_solo.csv
- スタート前: 記録の最初の姿勢 (スタートライン上) で止まった相手を流す
- 自車 (sim の /sim/render_state の速度) が動き出したら、記録の「相手が動き出した時刻」に合わせて再生を始める (両車とも同じ /run で出るため)
- 再生の終わりの後は最後の姿勢で止まる
受け取る側 (派生版 vehicle_sim) は、車どうしの衝突・LiDAR・超音波・ToF・/opponent_info でこれを相手として扱う。
ゴーストは押されても動かない (記録どおり走る) ので、接触したときは自車だけが半分の衝撃を受ける。
再生のきっかけは sim の描画状態から取る (/odom は車両側の推定なので読まない。2026-09-28)。
環境変数 GHOST_RATE で再生の速さを変えられる (既定 1.0)。GHOST_TOPIC で出し先 (既定 /sim/rival_state)。1 より大きくすると記録より速く走り、
後ろから自車に追いついて押す場面を作れる (他車に押された後の脱出の試験用)。
ファイルの 1 行目が '#hidden' なら相手を出さない (1 台で走らせるとき。コースの外に置くと
Unity のミニマップが相手の点を画面の決まった位置に描き、自車と一緒に動いて見える)。
"""
import csv, math, os, sys, time
import numpy as np
import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from std_msgs.msg import Float64MultiArray


def main():
    if open(sys.argv[1]).readline().startswith('#hidden'):
        rclpy.init()
        n = rclpy.create_node('ghost_replay')
        n.get_logger().info(f'ゴースト: {sys.argv[1]} は #hidden。相手を出さない (1 台で走る)')
        try:
            rclpy.spin(n)
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()
        return
    rows = list(csv.DictReader(open(sys.argv[1])))
    t = np.array([float(r['t']) for r in rows]); t -= t[0]
    x = np.array([float(r['x']) for r in rows]); y = np.array([float(r['y']) for r in rows])
    yaw = np.unwrap(np.array([float(r['yaw']) for r in rows])); v = np.array([float(r['v']) for r in rows])
    moving = np.nonzero(v > 0.05)[0]
    t_move = t[moving[0]] if len(moving) else 0.0
    rate = float(os.environ.get('GHOST_RATE', '1.0'))
    rclpy.init()
    n = rclpy.create_node('ghost_replay')
    # GHOST_TOPIC で出し先を変えられる (2 台目は /sim/rival2_state。✎ 2026-10-01、回帰の場面で 2 台目の止まった車を置く)
    pub = n.create_publisher(Float64MultiArray, os.environ.get('GHOST_TOPIC', '/sim/rival_state'), 10)
    st = {'start': None}

    def on_own(m):
        if st['start'] is None and len(m.data) > 13 and abs(m.data[13]) > 0.05:
            st['start'] = time.time()
            n.get_logger().info(f'自車が動き出した → ゴーストの再生を開始 (記録 {t_move:.1f} s から)')
    n.create_subscription(Float64MultiArray, '/sim/render_state', on_own, 10)

    def tick():
        now = time.time()
        tr = t_move + rate * (now - st['start']) if st['start'] is not None else t[0]
        tr = min(max(tr, t[0]), t[-1])
        px, py = float(np.interp(tr, t, x)), float(np.interp(tr, t, y))
        pyaw = float(math.atan2(math.sin(np.interp(tr, t, yaw)), math.cos(np.interp(tr, t, yaw))))
        pv = rate * float(np.interp(tr, t, v)) if st['start'] is not None else 0.0
        m = Float64MultiArray()
        m.data = [float(int(now)), float((now % 1) * 1e9), px, py, pyaw, float(tr), 0.0, 1.0, 0.0,
                  0.0, 0.0, 0.0, 0.0, pv, 0.0, 0.0, 0.0]
        pub.publish(m)
    n.create_timer(0.02, tick)
    n.get_logger().info(f'ゴースト: {sys.argv[1]} ({t[-1]:.0f} s、動き出し {t_move:.1f} s、再生の速さ ×{rate:g})。スタート位置 ({x[0]:.2f}, {y[0]:.2f})')
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
