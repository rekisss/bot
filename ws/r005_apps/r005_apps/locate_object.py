#!/usr/bin/env python3
# 步驟 12 A：紅色物體 → 3D 座標（base_link）
#
# v2（12/21）：同時算兩種方法，比較系統誤差
#   中心法：紅色像素的中心 (u,v) + 那一點的深度 → 會被「朝向相機的側面」拉過去
#   頂面法：每個紅色像素都換成 3D 點 → 轉到 base_link → 只留最高的那層（頂面）→ 取平均
# 發布 /target_point 的是頂面法（v4 拿掉中心法，只用頂面法）
#
# v3（12/26）：另外發 /locate_object/image/compressed（框出物體＋中心十字＋座標），給示教器「辨識」頁看
# v4（12/26 晚）：同時認好幾個方塊（每一塊分開算），發 /objects_info 給示教器點選
#   每個物體 8 個數字：x y z（base_link，公尺）、yaw（方塊轉幾度，弧度，0～90°）、u v w h（影像上的框，像素）
#   順序 = 影像上從左到右，跟畫面上的編號 1、2、3 一樣
#   /target_point 還是發「最大那塊」，goto_target.py 照舊能用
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
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener

TOP_BAND = 0.006      # 比最高點低多少以內算「頂面」（公尺）
VIEW_FPS = 6          # 畫好框的影像最多每秒發幾張（給示教器看，不用太多）
MIN_PIXELS = 50       # 一塊紅色至少幾個像素才算物體（太小是雜訊）
MAX_OBJECTS = 8


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Locate(Node):
    def __init__(self):
        super().__init__('locate_object')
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
        self.info_pub = self.create_publisher(Float32MultiArray, '/objects_info', 1)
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

    def publish_view(self, msg, bgr, objs=(), note=''):
        """畫框、編號、十字，壓成 JPEG 發出去（限速 VIEW_FPS）。選哪一個由示教器自己畫黃框"""
        if time.time() - self.view_t < 1.0 / VIEW_FPS:
            return
        self.view_t = time.time()
        img = bgr.copy()
        for i, o in enumerate(objs):
            x, y, w, h = o['box']
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.drawMarker(img, o['uv'], (0, 255, 255), cv2.MARKER_CROSS, 12, 2)
            cv2.putText(img, str(i + 1), (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(img, str(i + 1), (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
        if note:                              # putText 只能寫英文
            cv2.putText(img, note, (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(img, note, (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            out = CompressedImage()
            out.header = msg.header
            out.format = 'jpeg'
            out.data = jpg.tobytes()
            self.view_pub.publish(out)

    def publish_info(self, objs):
        m = Float32MultiArray()
        # 先收集成 list 再一次放進去：m.data 是 array('f')，用 += 接 list 會 TypeError 整支當掉（12/26 踩過）
        m.data = [float(v) for o in objs for v in (*o['xyz'], o['yaw'], *o['box'])]
        self.info_pub.publish(m)

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.K is None or self.depth is None:
            self.publish_view(msg, bgr, note='waiting for depth')
            return
        mask = self.find_mask(bgr)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)   # 🧠 連在一起的紅色 = 同一塊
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

        objs = []
        for k in range(1, n):                 # 0 是背景
            if stats[k, cv2.CC_STAT_AREA] < MIN_PIXELS:
                continue
            vs, us = np.nonzero(labels == k)
            z = self.depth[vs, us].astype(np.float64)
            ok = np.isfinite(z) & (z > 0)
            if ok.sum() < 20:
                continue
            P = to_base(us[ok], vs[ok], z[ok])
            top = P[P[:, 2] > P[:, 2].max() - TOP_BAND]          # 頂面法：只留最高那層
            # 🧠 方塊轉了幾度：頂面的點投影到桌面，找包住它們的最小矩形
            (_, _), (_, _), ang = cv2.minAreaRect((top[:, :2] * 1000).astype(np.float32))
            yaw = np.radians(ang) % (np.pi / 2)                  # 正方形轉 90° 一樣，所以只要 0～90°
            objs.append(dict(xyz=top.mean(axis=0), yaw=yaw, uv=(int(us.mean()), int(vs.mean())),
                             box=tuple(int(v) for v in stats[k, :4]), area=int(stats[k, cv2.CC_STAT_AREA])))
        objs.sort(key=lambda o: o['uv'][0])                      # 影像上從左到右編號
        objs = objs[:MAX_OBJECTS]
        self.publish_info(objs)
        if not objs:
            self.publish_view(msg, bgr, note='no red object')
            return
        big = max(objs, key=lambda o: o['area'])                 # /target_point：最大那塊（舊程式用）
        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.point.x, out.point.y, out.point.z = map(float, big['xyz'])
        self.pub.publish(out)
        self.publish_view(msg, bgr, objs, note=f'{len(objs)} object(s)')
        self.get_logger().info('  '.join(
            f'{i + 1}:({o["xyz"][0]:.3f}, {o["xyz"][1]:.3f}, {o["xyz"][2]:.3f}) {np.degrees(o["yaw"]):.0f}°'
            for i, o in enumerate(objs)))


def main():
    rclpy.init()
    rclpy.spin(Locate())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
