"""
兩桿平面手臂：FK / IK / 選解 / 動畫（每段都有註解的詳細版）
執行：python3 ik_full.py
輸出：終端機印出兩組解，並產生 ik_full.gif
"""
import math
import matplotlib
matplotlib.use("Agg")  # 不開視窗，直接存檔（WSL 沒螢幕也能跑）
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

# ========== 1. 設定（想實驗就改這裡）==========
L1 = 1.0                 # 第一桿長度
L2 = 1.0                 # 第二桿長度
TARGET = (1.0, 1.0)      # 末端要到的位置 (x, y)
CURRENT = (0.8, 0.5)     # 目前關節角 (q1, q2)，單位是弧度
FRAMES = 60              # 動畫轉動用幾張圖
OUTPUT = "ik_full.gif"


# ========== 2. FK：正運動學 ==========
def fk_joints(q1, q2):
    """給關節角，回傳三個點的 x 列表和 y 列表：基座、手肘、末端。"""
    x1 = L1 * math.cos(q1)              # 手肘位置
    y1 = L1 * math.sin(q1)
    x2 = x1 + L2 * math.cos(q1 + q2)    # 末端：第二桿角度是 q1+q2
    y2 = y1 + L2 * math.sin(q1 + q2)
    return (0, x1, x2), (0, y1, y2)


def fk(q1, q2):
    """只回傳末端座標，用來驗證 IK 算對沒有。"""
    xs, ys = fk_joints(q1, q2)
    return xs[2], ys[2]


# ========== 3. IK：逆運動學 ==========
def ik(x, y, elbow):
    """
    給目標 (x, y)，回傳 (q1, q2)；搆不到就回傳 None。
    elbow = +1 或 -1，代表手肘朝哪一側（兩組解）。
    """
    # 餘弦定理：r^2 = L1^2 + L2^2 + 2*L1*L2*cos(q2)
    c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c2) > 1:           # cos 不可能超過 1，代表太遠或太近，搆不到
        return None
    q2 = elbow * math.acos(c2)
    # q1 = 「基座指向目標的角度」減去「第二桿造成的偏移角」
    q1 = math.atan2(y, x) - math.atan2(L2 * math.sin(q2),
                                       L1 + L2 * math.cos(q2))
    return (q1, q2)


# ========== 4. 選解 ==========
def dist(sol, current):
    """兩組關節角的「距離」：各關節差的平方和，越小代表轉越少。"""
    return (sol[0] - current[0]) ** 2 + (sol[1] - current[1]) ** 2


def pick_closest(sols, current):
    """從多組解挑離 current 最近的一組。"""
    return min(sols, key=lambda s: dist(s, current))


# ========== 主程式 ==========
sols = [s for s in (ik(*TARGET, e) for e in (1, -1)) if s is not None]

if not sols:
    print("目標搆不到：", TARGET)
    raise SystemExit

# 驗證：每組解丟回 FK，應該回到目標
for e in (1, -1):
    s = ik(*TARGET, e)
    if s:
        print(f"elbow={e:+d}  q1={math.degrees(s[0]):.1f}度  "
              f"q2={math.degrees(s[1]):.1f}度  FK驗證={fk(*s)}")

best = pick_closest(sols, CURRENT)
print("選到的解（度）：", [round(math.degrees(a), 1) for a in best])

# ========== 5. 動畫 ==========
fig, ax = plt.subplots(figsize=(4, 4))
ax.set_xlim(-0.5, 2.2)
ax.set_ylim(-0.5, 2.2)
ax.set_aspect("equal")
ax.grid(True)
ax.plot(*TARGET, "r*", markersize=15)          # 紅星 = 目標

# 沒被選到的另一組解，用灰色虛線畫出來當對照
for s in sols:
    if s is not best:
        ox, oy = fk_joints(*s)
        ax.plot(ox, oy, "--", color="gray")

arm, = ax.plot([], [], "o-", lw=4)             # 會動的手臂
title = ax.set_title("")


def update(i):
    # t 從 0 走到 1，之後停住（最後 15 張停在終點）
    t = min(i / FRAMES, 1.0)
    # 線性內插：每個關節等速轉
    q1 = CURRENT[0] + (best[0] - CURRENT[0]) * t
    q2 = CURRENT[1] + (best[1] - CURRENT[1]) * t
    xs, ys = fk_joints(q1, q2)
    arm.set_data(xs, ys)
    title.set_text(f"q1={math.degrees(q1):.0f}  q2={math.degrees(q2):.0f}")
    return arm, title


anim = FuncAnimation(fig, update, frames=FRAMES + 15, interval=50)
anim.save(OUTPUT, writer=PillowWriter(fps=20))
print("存好了", OUTPUT)
