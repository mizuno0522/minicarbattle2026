#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
複数ドメインの車へ /run を「同時に」送る (unity/race2.sh のスタート合図)。

  python3 race_start.py 81 82

ドメインごとに `ros2 topic pub` を別々に叩くと、発見 (discovery) の待ちが
ドメインで違い、合図の到着が 2.7 秒ずれた (先に出た車が前の車に追いついて重なる)。
ここでは全ドメインの publisher を先に作り、どのドメインでも /run の購読者
(cmd_arbiter / race_manager / behavior_tree_node) が揃ってから、同じループで
一斉に送る。取りこぼし対策に 0.5 秒おきに数回送る (再アームは無害)。
"""

import sys
import time

import rclpy
from rclpy.context import Context
from std_msgs.msg import Bool

MIN_SUBSCRIBERS = 3


def main():
    domains = [int(d) for d in sys.argv[1:]]
    if not domains:
        print('usage: race_start.py DOMAIN [DOMAIN ...]')
        return 2
    pubs, nodes, ctxs = [], [], []
    for d in domains:
        ctx = Context()
        rclpy.init(context=ctx, domain_id=d)
        node = rclpy.create_node(f'race_start_{d}', context=ctx)
        pubs.append(node.create_publisher(Bool, '/run', 10))
        nodes.append(node)
        ctxs.append(ctx)

    t0 = time.time()
    while time.time() - t0 < 30.0:
        counts = [p.get_subscription_count() for p in pubs]
        if all(c >= MIN_SUBSCRIBERS for c in counts):
            break
        time.sleep(0.05)
    else:
        print(f'★購読者が揃わない: {dict(zip(domains, counts))}。そのまま送る')
    # 購読者側からもこちらを発見し終わるまで少し待つ (片側だけの発見だと落ちる)
    time.sleep(1.0)

    msg = Bool(data=True)
    for _ in range(6):
        for p in pubs:
            p.publish(msg)
        time.sleep(0.5)
    print(f'/run を同時送信: ドメイン {domains}')

    for n, c in zip(nodes, ctxs):
        n.destroy_node()
        rclpy.try_shutdown(context=c)
    return 0


if __name__ == '__main__':
    sys.exit(main())
