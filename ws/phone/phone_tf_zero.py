# 步驟 17-③：歸零版。第一筆合法資料當成 q0，之後送相對旋轉 r = q0⁻¹ ⊗ q
import json, math, socket
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

PORT = 50000

def mul(a, b):
    """四元數乘法 a ⊗ b，格式 (x, y, z, w)"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz)

def inv(q):
    """單位四元數的逆 = 共軛"""
    x, y, z, w = q
    return (-x, -y, -z, w)

class PhoneTF(Node):
    def __init__(self):
        super().__init__("phone_tf_zero")
        self.br = TransformBroadcaster(self)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", PORT))
        self.sock.setblocking(False)
        self.q0 = None
        self.create_timer(0.005, self.poll)
        self.get_logger().info("等待手機資料；第一筆合法資料會當成歸零姿態")

    def poll(self):
        d = None
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            try:
                d = json.loads(data)["sensordata"]["quaternion"]
            except (ValueError, KeyError):
                pass
        if d is None:
            return
        n = math.sqrt(d["x"]**2 + d["y"]**2 + d["z"]**2 + d["w"]**2)
        if n < 0.5:
            return
        q = (d["x"]/n, d["y"]/n, d["z"]/n, d["w"]/n)

        if self.q0 is None:
            self.q0 = q
            self.get_logger().info(f"歸零：q0 = {q}")

        q0 = self.q0
        r = mul(inv(q0), q)   # 自己推的：q = q0 ⊗ r → r = q0⁻¹ ⊗ q（以歸零時手機自己的軸）

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = "phone"
        t.transform.translation.z = 0.3
        t.transform.rotation.x, t.transform.rotation.y, \
            t.transform.rotation.z, t.transform.rotation.w = r
        self.br.sendTransform(t)

rclpy.init()
rclpy.spin(PhoneTF())
