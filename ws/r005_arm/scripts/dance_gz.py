import math
import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

SPEED = 2.0
SAFETY = 1.0
LIMITS = [2.9671, 1.85, 2.5, 3.1416, 1.85, 3.1416]   # 改回真正的 limit


def make_random_dancer():
    """每個關節抽 2 個隨機頻率 + 2 個隨機相位"""
    return [(random.uniform(0.3, 1.0), random.uniform(0, 6.28),
             random.uniform(0.8, 1.8), random.uniform(0, 6.28)) for _ in LIMITS]


def chaos(t, dancer):
    angles = []
    for lim, (f1, p1, f2, p2) in zip(LIMITS, dancer):
        mix = 0.6 * math.sin(f1 * t + p1) + 0.4 * math.sin(f2 * t + p2)   # 最大 ±1
        angles.append(SAFETY * lim * mix)
    return angles


class DanceGz(Node):
    def __init__(self):
        super().__init__('r005_dance_gz')
        self.pub_a = self.create_publisher(Float64MultiArray, '/arm_a/arm_controller/commands', 10)
        self.pub_b = self.create_publisher(Float64MultiArray, '/arm_b/arm_controller/commands', 10)
        self.dancer_a = make_random_dancer()   # 兩隻各抽各的，舞步不一樣
        self.dancer_b = make_random_dancer()
        self.t = 0.0
        self.timer = self.create_timer(0.02, self.tick)

    def tick(self):
        self.t += 0.02 * SPEED
        self.pub_a.publish(Float64MultiArray(data=chaos(self.t, self.dancer_a)))
        self.pub_b.publish(Float64MultiArray(data=chaos(self.t, self.dancer_b)))


def main():
    rclpy.init()
    try:
        rclpy.spin(DanceGz())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()