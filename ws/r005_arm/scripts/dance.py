import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

SPEED = 2.0


def flower_hand(t, mirror):
    s = -1 if mirror else 1          # B 隻做鏡像動作
    return [
        s * 0.5 * math.sin(0.5 * t),          # joint1 身體晃
        0.3 * math.sin(1.0 * t),              # joint2 點頭
        0.4 * math.sin(1.0 * t + 1.0),        # joint3 手臂晃
        s * 1.5 * math.sin(3.0 * t),          # joint4 手腕轉 🌀
        0.4 * math.sin(4.0 * t),              # joint5 手腕甩 🌀
        s * 2.0 * math.sin(5.0 * t + 0.5),    # joint6 末端轉 🌸
    ]


class DanceGz(Node):
    def __init__(self):
        super().__init__('r005_dance_gz')
        self.pub_a = self.create_publisher(Float64MultiArray, '/arm_a/arm_controller/commands', 10)
        self.pub_b = self.create_publisher(Float64MultiArray, '/arm_b/arm_controller/commands', 10)
        self.t = 0.0
        self.timer = self.create_timer(0.02, self.tick)

    def tick(self):
        self.t += 0.02 * SPEED
        self.pub_a.publish(Float64MultiArray(data=flower_hand(self.t, mirror=False)))
        self.pub_b.publish(Float64MultiArray(data=flower_hand(self.t, mirror=True)))


def main():
    rclpy.init()
    rclpy.spin(DanceGz())


if __name__ == '__main__':
    main()