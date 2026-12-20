"""ESP32-S3 CAM 的 MJPEG 串流 → ROS 2 /camera/image/compressed

電腦上的位置：~/ros2_ws/src/r005_apps/r005_apps/esp32_cam.py
setup.py 的 console_scripts 要有：'esp32_cam = r005_apps.esp32_cam:main',

執行：
  ros2 run r005_apps esp32_cam --ros-args -p url:=http://192.168.1.116:81/stream

說明見 docs/steps/16-esp32-camera.md
（2026-12-20 版：不用 OpenCV VideoCapture，自己切 JPEG，直接送 CompressedImage）
"""
import threading, time, urllib.request
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class Esp32Cam(Node):
    def __init__(self):
        super().__init__('esp32_cam')
        self.declare_parameter('url', 'http://192.168.1.116:81/stream')
        self.declare_parameter('frame_id', 'camera_optical_link')
        self.declare_parameter('fps', 15.0)
        self.url = self.get_parameter('url').value
        self.frame_id = self.get_parameter('frame_id').value

        # topic 名稱照 image_transport 慣例：<底名>/compressed
        self.pub = self.create_publisher(CompressedImage, '/camera/image/compressed', 10)
        self.latest = None
        self.lock = threading.Lock()
        self.count = 0
        self.get_logger().info('① node 啟動，publisher 已建立')

        # 背景一直讀，只留最新一張 → 不會越來越延遲
        threading.Thread(target=self.reader, daemon=True).start()
        self.create_timer(1.0 / self.get_parameter('fps').value, self.publish)

    def reader(self):
        while rclpy.ok():
            try:
                self.get_logger().info(f'② 連線到 {self.url} ...')
                stream = urllib.request.urlopen(self.url, timeout=5)
                self.get_logger().info('③ 串流連上了')
                buf = b''
                first = True
                while rclpy.ok():
                    chunk = stream.read(4096)
                    if not chunk:
                        raise ConnectionError('串流結束')
                    buf += chunk
                    a = buf.find(b'\xff\xd8')          # JPEG 開頭標記
                    b = buf.find(b'\xff\xd9', a + 2)   # JPEG 結尾標記
                    if a != -1 and b != -1:
                        jpg = buf[a:b + 2]
                        buf = buf[b + 2:]
                        if first:
                            self.get_logger().info(f'④ 收到第一張 JPEG，{len(jpg)} bytes')
                            first = False
                        with self.lock:
                            self.latest = jpg
                    elif len(buf) > 1_000_000:          # 找不到標記就清掉，避免越堆越大
                        buf = b''
            except Exception as e:
                self.get_logger().warn(f'鏡頭斷線：{e}，1 秒後重連')
                time.sleep(1)

    def publish(self):
        with self.lock:
            jpg, self.latest = self.latest, None
        if jpg is None:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        msg.data = jpg
        self.pub.publish(msg)
        self.count += 1
        if self.count % 30 == 0:                       # 每 30 張報一次
            self.get_logger().info(f'⑤ 已送出 {self.count} 張')


def main():
    rclpy.init()
    rclpy.spin(Esp32Cam())
    rclpy.shutdown()
