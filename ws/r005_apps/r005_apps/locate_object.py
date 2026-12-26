#!/usr/bin/env python3
# 步驟 12 A：紅色物體 → 3D 座標（base_link）
#
# v2（12/21）：同時算兩種方法，比較系統誤差
#   中心法：紅色像素的中心 (u,v) + 那一點的深度 → 會被「朝向相機的側面」拉過去
#   頂面法：每個紅色像素都換成 3D 點 → 轉到 base_link → 只留最高的那層（頂面）→ 取平均
# 發布 /target_point 的是頂面法（param method:=center 可以改回中心法）
#
# v3（12/26）：另外發 /locate_object/image/compressed（框出物體＋中心十字＋座標），給示教器「辨識」頁看
#
# 注意：Gazebo 影像的 header 是 camera_link（步驟 11 改的），但像素公式算出來的是
#       optical 慣例（Z 朝前），所以座標系固定用 camera_link_optical。
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener

TOP_BAND = 0.006      # 比最高點低多少以內算「頂面」（公尺）
VIEW_FPS = 6          # 畫好框的影像最多每秒發幾張（給示教器看，不用太多）


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Locate(Node):
    def __init__(self):
        super().__init__('locate_object')
        self.declare_parameter('method', 'top')       # top / center
        self.bridge = CvBridge()
        self.K = None
        self.depth = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 10)
        self.create_subscription(Image, '/camera/image', self.on_image, 10)
        self.pub = self.create_publisher(PointStamped, '/target_point', 10)
        self.view_pub = self.create_publisher(CompressedImage, '/locate_object/image/compressed', 1)
        self.view_t = 0.0

    def on_info(self, msg):
        self.K = msg.k                        # [fx,0,cx, 0,fy,cy, 0,0,1]

    def on_depth(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')

    # ★ 找物體：回傳「物體的像素遮罩」。B 段換成 YOLO 只改這裡（用框框當遮罩）
    def find_mask(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        return cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) | \
               cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))

    def publish_view(self, msg, bgr, box=None, center=None, xyz=None, note=''):
        """畫框、十字、座標，壓成 JPEG 發出去（限速 VIEW_FPS）"""
        if time.time() - self.view_t < 1.0 / VIEW_FPS:
            return
        self.view_t = time.time()
        img = bgr.copy()
        if box is not None:
            x, y, w, h = box
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        if center is not None:
            cv2.drawMarker(img, center, (0, 255, 255), cv2.MARKER_CROSS, 16, 2)
        text = note if xyz is None else f'({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m'
        if text:                              # putText 只能寫英文
            cv2.putText(img, text, (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(img, text, (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            out = CompressedImage()
            out.header = msg.header
            out.format = 'jpeg'
            out.data = jpg.tobytes()
            self.view_pub.publish(out)

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.K is None or self.depth is None:
            self.publish_view(msg, bgr, note='waiting for depth')
            return
        mask = self.find_mask(bgr)
        vs, us = np.nonzero(mask)
        if len(us) < 50:                      # 紅色太少 = 沒看到
            self.publish_view(msg, bgr, note='no red object')
            return
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        box = cv2.boundingRect(max(cnts, key=cv2.contourArea))   # 最大那塊紅色的外框
        fx, cx, fy, cy = self.K[0], self.K[2], self.K[4], self.K[5]
        try:
            t = self.tf.lookup_transform('base_link', 'camera_link_optical', Time())
        except Exception as e:
            self.get_logger().warn(f'TF 還沒好：{e}')
            return
        R = quat_to_R(t.transform.rotation)
        T = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])

        def to_base(u, v, z):                 # 像素 + 深度 → 相機座標 → base_link
            p = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=-1)
            return p @ R.T + T

        # 中心法
        uc, vc = int(us.mean()), int(vs.mean())
        zc = float(self.depth[vc, uc])
        center = to_base(np.array(uc), np.array(vc), np.array(zc)) if np.isfinite(zc) and zc > 0 else None

        # 頂面法
        z = self.depth[vs, us].astype(np.float64)
        ok = np.isfinite(z) & (z > 0)
        if ok.sum() < 20:
            self.publish_view(msg, bgr, box, (uc, vc), note='no depth on object')
            return
        P = to_base(us[ok], vs[ok], z[ok])
        top = P[P[:, 2] > P[:, 2].max() - TOP_BAND]
        topc = top.mean(axis=0)

        use = center if self.get_parameter('method').value == 'center' and center is not None else topc
        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.point.x, out.point.y, out.point.z = map(float, use)
        self.pub.publish(out)
        self.publish_view(msg, bgr, box, (uc, vc), use)

        c = '沒有深度' if center is None else f'({center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f})'
        self.get_logger().info(
            f'中心法 {c}   頂面法 ({topc[0]:.3f}, {topc[1]:.3f}, {topc[2]:.3f})  '
            f'[紅色 {len(us)} 點，頂面 {len(top)} 點]')


def main():
    rclpy.init()
    rclpy.spin(Locate())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
