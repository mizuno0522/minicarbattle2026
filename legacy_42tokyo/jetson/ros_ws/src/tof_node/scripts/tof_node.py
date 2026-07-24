#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from cv_bridge import CvBridge
import numpy as np
import ArducamDepthCamera as ac

MAX_DISTANCE = 4000  # mm
CONFIDENCE_THRESHOLD = 30

class ToFNode(Node):
    def __init__(self):
        super().__init__('tof_node')
        self.pub_image = self.create_publisher(Image, '/depth_image', 10)
        self.pub_cloud = self.create_publisher(PointCloud2, '/point_cloud', 10)
        self.bridge = CvBridge()
        self.cam = ac.ArducamCamera()
        ret = self.cam.open(ac.Connection.CSI, 0)
        if ret != 0:
            self.get_logger().error(f"Failed to open camera. Error code: {ret}")
            return
        ret = self.cam.start(ac.FrameType.DEPTH)
        if ret != 0:
            self.get_logger().error(f"Failed to start camera. Error code: {ret}")
            self.cam.close()
            return
        self.cam.setControl(ac.Control.RANGE, MAX_DISTANCE)
        self.range = self.cam.getControl(ac.Control.RANGE)
        self.timer = self.create_timer(0.05, self.capture_and_publish)  # 20Hz

    def capture_and_publish(self):
        frame = self.cam.requestFrame(2000)
        if frame is not None and isinstance(frame, ac.DepthData):
            depth_buf = frame.depth_data
            confidence_buf = frame.confidence_data
            # 信頼度フィルタ
            depth_buf[confidence_buf < CONFIDENCE_THRESHOLD] = 0
            # --- Publish depth image (mono16, mm単位) ---
            depth_image = depth_buf.astype(np.uint16)
            msg_img = self.bridge.cv2_to_imgmsg(depth_image, encoding='mono16')
            msg_img.header.stamp = self.get_clock().now().to_msg()
            msg_img.header.frame_id = 'tof_camera'
            self.pub_image.publish(msg_img)
            # --- Generate point cloud (m単位) ---
            z = depth_buf.astype(np.float32) / 1000.0  # mm→m
            z[z <= 0] = np.nan
            h, w = z.shape
            u = np.arange(w)
            v = np.arange(h)
            uu, vv = np.meshgrid(u, v)
            fx = self.cam.getControl(ac.Control.INTRINSIC_FX) / 100.0
            fy = self.cam.getControl(ac.Control.INTRINSIC_FY) / 100.0
            x = (uu - w / 2) * z / fx
            y = (vv - h / 2) * z / fy
            points = np.stack((x, y, z), axis=-1)
            points = points[~np.isnan(points).any(axis=-1)]  # 無効値除去
            header = msg_img.header
            cloud_msg = point_cloud2.create_cloud_xyz32(header, points.reshape(-1, 3))
            self.pub_cloud.publish(cloud_msg)
            # Release frame
            self.cam.releaseFrame(frame)

    def destroy_node(self):
        self.cam.stop()
        self.cam.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ToFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
