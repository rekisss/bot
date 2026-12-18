# 步驟 17-RViz：把手機的絕對姿態送成 TF world -> phone
import json, math, socket
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

PORT = 50000

class PhoneTF(Node):
    def __init__(self):
        super().__init__("phone_tf")
        self.br = TransformBroadcaster(self)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", PORT))
        self.sock.setblocking(False)
        self.create_timer(0.005, self.poll)
        self.get_logger().info(f"等待手機資料，port {PORT}")

    def poll(self):
        q = None
        while True:                      # 只留最新一筆
            try:
                data, _ = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            try:
                q = json.loads(data)["sensordata"]["quaternion"]
            except (ValueError, KeyError):
                pass
        if q is None:
            return
        n = math.sqrt(q["x"]**2 + q["y"]**2 + q["z"]**2 + q["w"]**2)
        if n < 0.5:                      # 全 0 的第一筆丟掉
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = "phone"
        t.transform.translation.z = 0.3  # 浮在半空中比較好看
        t.transform.rotation.x = q["x"] / n
        t.transform.rotation.y = q["y"] / n
        t.transform.rotation.z = q["z"] / n
        t.transform.rotation.w = q["w"] / n
        self.br.sendTransform(t)

rclpy.init()
rclpy.spin(PhoneTF())
