#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import numpy as np
from PIL import Image

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from nav_msgs.msg import OccupancyGrid, MapMetaData
from nav_msgs.srv import GetMap
from ament_index_python.packages import get_package_share_directory

class MapServer(Node):
    def __init__(self):
        super().__init__('map_server')

        # --- QoS: Nav2 互換（重要：Transient Local で過去のデータを保持） ---
        qos_latched = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        # --- パラメータ ---
        self.declare_parameter('resolution', 0.01)
        self.declare_parameter('map_package', 'map_srv')
        self.declare_parameter('map_image', 'course_map.png')
        self.declare_parameter('flip_vertical', True)
        self.declare_parameter('flip_horizontal', True)
        self.declare_parameter('rotate_90', 0)

        resolution = float(self.get_parameter('resolution').value)
        pkg_name = self.get_parameter('map_package').value
        image_name = self.get_parameter('map_image').value
        flip_v = self.get_parameter('flip_vertical').value
        flip_h = self.get_parameter('flip_horizontal').value
        rot90 = int(self.get_parameter('rotate_90').value)

        # --- 画像読み込みと加工 ---
        try:
            pkg_share = get_package_share_directory(pkg_name)
            image_path = os.path.join(pkg_share, 'map', image_name)
            img = Image.open(image_path).convert('L')
        except Exception as e:
            self.get_logger().error(f"Failed to load map image: {e}")
            return

        img = np.array(img)
        if flip_v: img = np.flipud(img)
        if flip_h: img = np.fliplr(img)
        if rot90 in [1, 2, 3]: img = np.rot90(img, k=rot90)

        # NumPy配列をOccupancyGrid形式（0-100）に変換
        # PILで読み込むと値が上下反転するため、再度反転してROS座標系に合わせる
        img = np.flipud(img) 
        data = np.where(img < 128, 100, 0).astype(np.int8)
        data_list = data.flatten().tolist()
        height, width = img.shape

        # --- OccupancyGrid メッセージの固定部分を作成 ---
        self.map_msg = OccupancyGrid()
        self.map_msg.header.frame_id = 'map'
        self.map_msg.info.resolution = resolution
        self.map_msg.info.width = width
        self.map_msg.info.height = height
        self.map_msg.info.origin.position.x = - (width * resolution) / 2.0
        self.map_msg.info.origin.position.y = - (height * resolution) / 2.0
        self.map_msg.info.origin.position.z = 0.0
        self.map_msg.info.origin.orientation.w = 1.0
        self.map_msg.data = data_list

        # --- Publishers / Service ---
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', qos_latched)
        self.meta_pub = self.create_publisher(MapMetaData, 'map_metadata', qos_latched)
        self.get_map_srv = self.create_service(GetMap, 'map', self.get_map_callback)

        # 地図は頻繁に送る必要はないため、周期を長く（または1回のみ）にする
        # 周期的に送ることで、RViz2が後から起動しても確実に受け取れるようにする
        self.timer = self.create_timer(2.0, self.publish_map)

        self.get_logger().info("Adjustable Map Server started. Publishing to /map")

    def get_map_callback(self, request, response):
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        response.map = self.map_msg
        return response

    def publish_map(self):
        # 現在時刻をスタンプ
        now = self.get_clock().now().to_msg()
        self.map_msg.header.stamp = now
        self.map_msg.info.map_load_time = now
        
        self.map_pub.publish(self.map_msg)
        self.meta_pub.publish(self.map_msg.info)

def main(args=None):
    rclpy.init(args=args)
    node = MapServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
