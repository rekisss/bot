#!/usr/bin/env python3
"""看 CompressedImage（ESP32 鏡頭）：rqt_image_view 下拉選單常常不列 .../compressed，用這個最穩。

python3 ~/bot/tools/view_compressed.py [topic]      預設 /camera/image/compressed
視窗上按 q 或 Esc 關掉
"""
import sys
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class View(Node):
    def __init__(self, topic):
        super().__init__('view_compressed')
        self.img, self.n, self.t0, self.fps = None, 0, time.time(), 0.0
        self.got, self.bad = 0, 0
        self.create_timer(2.0, lambda: self.get_logger().info(f'收到 {self.got} 張、解不開 {self.bad} 張'))
        self.create_subscription(CompressedImage, topic, self.cb, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, topic, self.cb, 10)   # reliable 的 publisher 也收得到
        self.get_logger().info(f'看 {topic}（按 q 關掉）')

    def cb(self, msg):
        self.got += 1
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            self.bad += 1
            return
        self.img = img
        self.n += 1
        if time.time() - self.t0 >= 1.0:
            self.fps, self.n, self.t0 = self.n / (time.time() - self.t0), 0, time.time()


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/camera/image/compressed'
    rclpy.init()
    node = View(topic)
    win = 'ESP32 camera'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.img is not None:
            show = node.img.copy()
            cv2.putText(show, f'{node.fps:.1f} fps', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow(win, show)
        if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
            break
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
