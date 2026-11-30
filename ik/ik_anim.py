"""從 current 轉到 IK 選出的解，存成 ik_anim.gif。
執行：python3 ik_anim.py
"""
import math
import matplotlib
matplotlib.use("Agg")  # 不開視窗，直接存檔
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

L1 = L2 = 1.0  # 兩桿長度都是 1


def fk_joints(q1, q2):
    x1, y1 = L1*math.cos(q1), L1*math.sin(q1)
    x2 = x1 + L2*math.cos(q1+q2)
    y2 = y1 + L2*math.sin(q1+q2)
    return (0, x1, x2), (0, y1, y2)


def ik(x, y, elbow):
    c2 = (x*x + y*y - L1*L1 - L2*L2) / (2*L1*L2)
    if abs(c2) > 1:
        return None
    q2 = elbow * math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(L2*math.sin(q2), L1 + L2*math.cos(q2))
    return (q1, q2)


target = (1.0, 1.0)
current = (0.8, 0.5)   # 改這裡做實驗

sols = [s for s in (ik(*target, e) for e in (1, -1)) if s]
dist = lambda s: (s[0]-current[0])**2 + (s[1]-current[1])**2
best = min(sols, key=dist)
other = [s for s in sols if s is not best][0]

N = 60
fig, ax = plt.subplots(figsize=(4, 4))
ax.set_xlim(-0.5, 2.2); ax.set_ylim(-0.5, 2.2)
ax.set_aspect("equal"); ax.grid(True)
ax.plot(*target, "r*", markersize=15)

ox, oy = fk_joints(*other)
ax.plot(ox, oy, "--", color="gray")        # 另一組解
arm, = ax.plot([], [], "o-", lw=4)
title = ax.set_title("")


def update(i):
    t = min(i / N, 1.0)
    q1 = current[0] + (best[0]-current[0]) * t
    q2 = current[1] + (best[1]-current[1]) * t
    xs, ys = fk_joints(q1, q2)
    arm.set_data(xs, ys)
    title.set_text(f"q1={math.degrees(q1):.0f}  q2={math.degrees(q2):.0f}")
    return arm, title


anim = FuncAnimation(fig, update, frames=N+15, interval=50)
anim.save("ik_anim.gif", writer=PillowWriter(fps=20))
print("存好了 ik_anim.gif")
