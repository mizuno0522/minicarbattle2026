#!/usr/bin/env python3
"""車の中 (ドメイン 52・ループバックだけ) と PC (ドメイン 42・網) の間で、決めた話題だけを中継する橋。

2026-10-15 ユーザー方針: 実機は PC と切れても走り続け、つながり直したら元に戻る。車の走行はこの橋に頼らない
(橋が止まっても、網が消えても、車の中の通信はループバックだけなので止まらない)。
網のアドレスが変わると Cyclone は古いアドレスを相手に知らせ続けるので、PC 側の参加者は作り直すしかない
→ 見張り役 net_watch.py がこのプロセスごと作り直す。このプロセスは自分では網の変化を追わない。

usage: net_bridge.py [--config net_bridge.yaml] [--pc-timeout 0]
  CYCLONEDDS_URI はドメインごとに網を分けた設定 (cyclonedds_car.xml) を指すこと。
  中継は直列化したまま (raw) 渡すので、型の中身は解かない。
  --pc-timeout N: PC からの心拍 (/pc/heartbeat) を一度受けたあと N 秒途絶えたら終了コード 3 で抜ける
                  (見張り役が作り直す)。0 なら見ない。
"""
import argparse, os, sys, threading, time, importlib, json
import yaml
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, String

S = os.path.dirname(os.path.abspath(__file__))


def msg_type(name):  # 'nav_msgs/msg/Odometry' or 'nav_msgs/Odometry'
    p = name.split('/')
    pkg, cls = p[0], p[-1]
    return getattr(importlib.import_module(f'{pkg}.msg'), cls)


def qos(reliable=True, latched=False, depth=1):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


def make_node(domain, name):
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node(name, context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    return ctx, node, ex


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(S, 'net_bridge.yaml'))
    ap.add_argument('--pc-timeout', type=float, default=0.0)
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    car_dom, pc_dom = int(cfg.get('car_domain', 52)), int(cfg.get('pc_domain', 42))

    cctx, car, cex = make_node(car_dom, 'net_bridge_car')
    pctx, pc, pex = make_node(pc_dom, 'net_bridge_pc')
    lock = threading.Lock()
    stat = {'fwd': 0, 'rev': 0, 'last_pc': None, 'drop_rate': 0}
    keep = []

    # 車 → PC (監視)。rate_hz で間引く。PC の RViz は既定で reliable を求めるので PC 側は reliable・深さ 1
    for t in cfg.get('car_to_pc', []):
        T = msg_type(t['type'])
        latched = bool(t.get('latched', False))
        period = 1.0 / float(t['rate_hz']) if t.get('rate_hz') else 0.0
        pub = pc.create_publisher(T, t.get('pc_topic', t['topic']), qos(True, latched, 1))
        last = [0.0]

        def cb(raw, pub=pub, period=period, last=last, name=t['topic']):
            now = time.monotonic()
            if period and now - last[0] < 0.8 * period:  # 届く間隔の揺れで半分に落ちないよう 2 割の余裕
                stat['drop_rate'] += 1
                return
            last[0] = now
            try:
                pub.publish(raw)
                stat['fwd'] += 1
            except Exception as e:  # PC 側の網が落ちていても車側を巻き込まない
                print(f'送れない {name}: {e}', flush=True)
        # 車側の購読は best effort なら reliable / best effort どちらの送り手にも合う。latched は transient_local で受ける
        sub_q = qos(not t.get('best_effort', True), latched, 5 if latched else 1)
        keep.append(car.create_subscription(T, t['topic'], cb, sub_q, raw=True))

    # PC → 車 (指示)。間引かない・取りこぼさないよう reliable 深さ 10。latched にしない
    # (作り直した橋が古い指示をもう一度流さないため)
    for t in cfg.get('pc_to_car', []):
        T = msg_type(t['type'])
        pub = car.create_publisher(T, t.get('car_topic', t['topic']), qos(True, False, 10))

        def cb(raw, pub=pub, name=t['topic']):
            stat['last_pc'] = time.monotonic()
            pub.publish(raw)
            stat['rev'] += 1
            print(f'PC → 車 {name}', flush=True)
        keep.append(pc.create_subscription(T, t['topic'], cb, qos(True, False, 10), raw=True))

    # 心拍: PC へは /car/link (2 Hz)、PC からは /pc/heartbeat (何の型でもよい → raw で受ける)、
    # 車の中へは /net/pc_link (PC の心拍か指示が 3 s 以内に来たか)。車の走行はこれを見ない (表示と記録用)
    pub_link = pc.create_publisher(String, '/car/link', qos(True, False, 1))
    pub_pc_ok = car.create_publisher(Bool, '/net/pc_link', qos(True, False, 1))
    hb_type = msg_type(cfg.get('pc_heartbeat_type', 'std_msgs/msg/Empty'))

    def hb(raw):
        stat['last_pc'] = time.monotonic()
    keep.append(pc.create_subscription(hb_type, '/pc/heartbeat', hb, qos(False, False, 1), raw=True))
    t0 = time.monotonic()
    seq = [0]

    def tick():
        seq[0] += 1
        now = time.monotonic()
        age = None if stat['last_pc'] is None else now - stat['last_pc']
        try:
            pub_link.publish(String(data=json.dumps({'seq': seq[0], 'up_s': round(now - t0, 1),
                                                     'fwd': stat['fwd'], 'rev': stat['rev']})))
        except Exception as e:
            print(f'心拍を送れない: {e}', flush=True)
        pub_pc_ok.publish(Bool(data=age is not None and age < 3.0))
        if a.pc_timeout > 0 and age is not None and age > a.pc_timeout:
            print(f'PC の心拍が {age:.1f} s 途絶えた → 作り直しを頼む (終了 3)', flush=True)
            os._exit(3)
        if seq[0] % 20 == 0:
            print(f'中継 車→PC {stat["fwd"]} (間引き {stat["drop_rate"]})・PC→車 {stat["rev"]}・'
                  f'PC の心拍 {"なし" if age is None else f"{age:.1f} s 前"}', flush=True)
    car.create_timer(0.5, tick)

    th = threading.Thread(target=pex.spin, daemon=True)
    th.start()
    print(f'橋を起動: 車 {car_dom} ↔ PC {pc_dom}  車→PC {len(cfg.get("car_to_pc", []))} 本・'
          f'PC→車 {len(cfg.get("pc_to_car", []))} 本', flush=True)
    try:
        cex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        os._exit(0)  # 網が落ちていると後片付けで固まることがあるので待たない


if __name__ == '__main__':
    main()
