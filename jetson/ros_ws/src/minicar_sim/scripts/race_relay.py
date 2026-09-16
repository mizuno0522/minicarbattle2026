#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
複数台レース表示用の中継: 別の ROS_DOMAIN_ID で走る車の /sim/render_state を
Unity が繋がっているドメインへ /sim/rival_state として転送する。

  python3 race_relay.py --src-domain 82 --dst-domain 81

各車は vehicle_sim + 車両スタック一式を自分のドメインで動かす (トピック名が
絶対パスなので、ドメインで分けるのが一番確実)。Unity (1 本の TCP 接続) は
自車を /sim/render_state、相手を /sim/rival_state で受けて 2 台とも描く。

★ 表示だけの中継。相手の車は互いのセンサに写らず、接触もしない (ゴースト対戦)。
"""

import argparse

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src-domain', type=int, required=True)
    ap.add_argument('--dst-domain', type=int, required=True)
    ap.add_argument('--src-topic', default='/sim/render_state')
    ap.add_argument('--dst-topic', default='/sim/rival_state')
    a = ap.parse_args()

    src_ctx, dst_ctx = Context(), Context()
    rclpy.init(context=src_ctx, domain_id=a.src_domain)
    rclpy.init(context=dst_ctx, domain_id=a.dst_domain)
    src = rclpy.create_node('race_relay_src', context=src_ctx)
    dst = rclpy.create_node('race_relay_dst', context=dst_ctx)
    pub = dst.create_publisher(Float64MultiArray, a.dst_topic, 10)
    src.create_subscription(Float64MultiArray, a.src_topic, pub.publish, 10)
    src.get_logger().info(
        f'{a.src_topic}@{a.src_domain} → {a.dst_topic}@{a.dst_domain}')

    ex = SingleThreadedExecutor(context=src_ctx)
    ex.add_node(src)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        src.destroy_node()
        dst.destroy_node()
        rclpy.try_shutdown(context=src_ctx)
        rclpy.try_shutdown(context=dst_ctx)


if __name__ == '__main__':
    main()
