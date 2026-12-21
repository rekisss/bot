#!/usr/bin/env python3
# 步驟 12 A：紅色物體 → 像素 (u,v) + 深度 → camera_link_optical → base_link
# 注意：Gazebo 影像的 header 是 camera_link（步驟 11 改的），但像素公式算出來的是 optical 慣例（Z 朝前），
#       所以這裡固定標 camera_link_optical，讓 TF 幫忙轉。
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  讓 tf.transform 認得 PointStamped


class Locate(Node):
    def __init__(self):
        super().__init__('locate_object')
        self.bridge = CvBridge()
        self.K = None          # 相機內參
        self.depth = None      # 最新一張深度圖
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 10)
        self.create_subscription(Image, '/camera/image', self.on_image, 10)
        self.pub = self.create_publisher(PointStamped, '/target_point', 10)

    def on_info(self, msg):
        self.K = msg.k                        # [fx,0,cx, 0,fy,cy, 0,0,1]

    def on_depth(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')

    # ★ 只有這個函式在「找物體」；B 段換成 YOLO 只改這裡
    def find_pixel(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) | \
               cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
        m = cv2.moments(mask)
        if m['m00'] < 50:                     # 紅色太少 = 沒看到
            return None
        return int(m['m10'] / m['m00']), int(m['m01'] / m['m00'])

    def on_image(self, msg):
        if self.K is None or self.depth is None:
            return
        px = self.find_pixel(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        if px is None:
            return
        u, v = px
        z = float(self.depth[v, u])
        if not np.isfinite(z) or z <= 0:
            return
        fx, cx, fy, cy = self.K[0], self.K[2], self.K[4], self.K[5]

        p = PointStamped()
        p.header.stamp = msg.header.stamp
        p.header.frame_id = 'camera_link_optical'
        p.point.x = (u - cx) * z / fx
        p.point.y = (v - cy) * z / fy
        p.point.z = z
        try:
            q = self.tf.transform(p, 'base_link', timeout=Duration(seconds=0.2))
        except Exception as e:
            self.get_logger().warn(f'TF 還沒好：{e}')
            return
        self.pub.publish(q)
        self.get_logger().info(
            f'像素 ({u},{v}) 深度 {z:.2f} m → base_link '
            f'({q.point.x:.3f}, {q.point.y:.3f}, {q.point.z:.3f})')


def main():
    rclpy.init()
    rclpy.spin(Locate())
    rclpy.shutdown()


if __name__ == '__main__':      # B 段在 venv 裡直接用 python3 跑時需要
    main()
