"""兩桿平面手臂 IK：手算的公式用 Python 驗證，再加上 pick_closest 選解。
執行：python3 ik_2link.py
"""
import math

l1, l2 = 1.0, 1.0


def fk(q1, q2):
    x = l1*math.cos(q1) + l2*math.cos(q1+q2)
    y = l1*math.sin(q1) + l2*math.sin(q1+q2)
    return x, y


def ik(x, y, elbow=1):
    c2 = (x**2 + y**2 - l1**2 - l2**2) / (2 * l1 * l2)
    if abs(c2) > 1:
        return None  # 搆不到
    q2 = elbow * math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(l2*math.sin(q2), l1 + l2*math.cos(q2))
    return q1, q2


def pick_closest(target, current):
    """兩組解裡，選離目前關節角最近的那組（轉最少）。"""
    sols = [ik(*target, e) for e in (1, -1)]  # e 是手肘方向，只能是 1 或 -1
    sols = [s for s in sols if s]
    return min(sols, key=lambda s: (s[0]-current[0])**2 + (s[1]-current[1])**2)


target = (1.0, 1.0)
for elbow in (1, -1):
    sol = ik(*target, elbow)
    print(elbow, sol, fk(*sol) if sol else "unreachable")

print(pick_closest((1.0, 1.0), (0.2, 1.3)))   # → (0.0, 1.571)
print(pick_closest((1.0, 1.0), (1.4, -1.3)))  # → (1.571, -1.571)
print(pick_closest((1.0, 1.0), (0.8, 0.0)))   # 幾乎平手 → (1.571, -1.571)
print(pick_closest((1.0, 1.0), (0.8, 0.5)))   # → (0.0, 1.571)
