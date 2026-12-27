#!/usr/bin/env python3
"""自動夾放：看到紅方塊就夾起來，放進藍色盒子；盒子被移走也會自己找到新位置（12/26）

用法（WSL，start_all 開著的時候；不用開「辨識」，手機遙控要先關掉）：
  python3 spawn_boxes.py 3        # 隨機放 3 個紅方塊
  python3 spawn_boxes.py tray     # 放藍色盒子；已經有的話 = 把盒子搬到別的地方
  python3 pick_place.py           # 開始工作，做完會等新的方塊，Ctrl+C 結束
  --to=0.30,-0.15   不用盒子，放到指定的位置（base_link 座標，公尺）；放滿一排會往旁邊排
  --once            全部放完就結束
  --aim=x,y,頂面高,角度   只到「準備夾」：停在方塊上方、張開夾爪、手腕鏡頭對準，不往下夾（示教器「走過去」用的）
  --speed 0.6       整體速度倍率（預設 1）
  --no-window       不開畫面

🧠 為什麼不用一步一步教：程式裡沒有寫死任何位置，只有「規則」
   找方塊 → 飛到正上方 → 手腕鏡頭對準 → 往下夾 → 夾到了嗎？ → 找盒子 → 去放 → 再找下一個（狀態機，下面 Worker.step）
   相機每張畫面都重算一次位置，手臂每 1/40 秒往「最新的」位置修正 → 目標移動也追得到
🧠 為什麼要換手腕鏡頭（12/27 作者的想法）：靠近時手會擋住環境相機，又急著往下衝 → 指尖把方塊撞歪 1.5 cm
   自己不知道 → 只夾到邊邊 → 抬起來就滑掉。所以先停在上方 HOVER 高，用手腕鏡頭重新量一次再垂直下去
   手腕鏡頭沒有深度也能算位置：方塊頂面多高已經知道（環境相機量過），視線跟那個平面的交點就是答案
🧠 為什麼比 goto_target 快：不用每次叫 MoveIt 規劃、停下來再規劃下一段，移動和下降是連在一起的
   代價：不會避開障礙物（只會先抬高再平移）→ 只給模擬用

換成 YOLO（步驟 12 B）：只要改 Vision.find()，後面都不用動
"""
import argparse
import math
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np

import phone_teleop as T
from phone_teleop import JOINTS, RATE, START, Arm, Gripper

TOOL_TO_TIP = 0.015         # tool0 到指尖
MAX_TOP = 0.07              # 頂面高於這個 = 夾在半空中的，不是桌上的東西
MIN_PIXELS = 40
R_MIN, R_MAX = 0.255, 0.42  # 夾爪朝下時碰得到桌面的範圍（離底座中心）。12/27：0.25 以內手肘彎到極限，降不下去
TRAVEL = 0.12               # 平移時 tool0 的高度
CLEAR = 0.085               # 低於這個高度不准大幅平移（會撞到旁邊的方塊、盒子）
HOVER = 0.10                # 夾之前先停在 tool0 離桌面多高的地方，用手腕鏡頭對準
JOINT_VEL = 2.0             # 關節最快幾 rad/s（URDF 極限 3.14）


def wrap(a, period=2 * math.pi):
    return (a + period / 2) % period - period / 2


# ---------------------------------------------------------------- 眼睛
class Vision:
    """環境相機一張彩色 + 一張深度 → 桌上有哪些方塊、盒子在哪"""

    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        self.R, self.p = np.eye(3), np.zeros(3)         # 相機裝在哪（固定的，從 URDF 算一次就好）
        for _, R0, p0, _ in Arm.chain(by_child, 'camera_link_optical'):
            self.p = self.p + self.R @ p0
            self.R = self.R @ R0
        self.boxes, self.tray = [], None                # tray = dict(xy, yaw, size, top, t)
        self.t = 0.0
        self.tray_try = None

    # ★ 這裡決定「哪些像素是方塊、哪些是盒子」。現在看顏色，之後換 YOLO 只改這個函式
    @staticmethod
    def find(bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        red = cv2.inRange(hsv, (0, 120, 60), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 60), (180, 255, 255))
        blue = cv2.inRange(hsv, (100, 120, 40), (130, 255, 255))
        return red, blue

    def points(self, mask, depth, K):
        """像素 + 深度 → 相機座標 → base_link 座標"""
        v, u = np.nonzero(mask)
        z = depth[v, u].astype(float)
        ok = np.isfinite(z) & (z > 0)
        u, v, z = u[ok], v[ok], z[ok]
        P = np.stack([(u - K[2]) * z / K[0], (v - K[5]) * z / K[4], z], axis=1)
        return P @ self.R.T + self.p

    @staticmethod
    def rect(P):
        """包住這些點的最小矩形（從正上方看）：中心、短邊方向的角度、(短邊, 長邊)"""
        c, (w, h), a = cv2.minAreaRect((P[:, :2] * 1000).astype(np.float32))
        a = math.radians(a) + (0 if w <= h else math.pi / 2)
        return np.array(c) / 1000, a, np.array(sorted((w, h))) / 1000

    def update(self, bgr, depth, K, t):
        red, blue = self.find(bgr)
        self.see_tray(blue, depth, K, t)
        old, boxes = self.boxes, []
        n, lab, st, _ = cv2.connectedComponentsWithStats(red)
        for k in range(1, n):
            if st[k, cv2.CC_STAT_AREA] < MIN_PIXELS:
                continue
            P = self.points(lab == k, depth, K)
            if len(P) < 20:
                continue
            top_z = np.percentile(P[:, 2], 98)
            if not 0.012 < top_z < MAX_TOP:
                continue
            top = P[P[:, 2] > top_z - 0.006]
            if len(top) < 10:
                continue
            xy, yaw, size = self.rect(top)
            if size[0] < 0.015:                         # 只露出一條邊：大部分被手臂擋住了
                continue
            b = dict(xy=xy, yaw=yaw, size=size, top=top_z, seen=1, uv=tuple(int(x) for x in st[k, :4]))
            for o in old:                               # 跟上一張同一個地方 → 累計「穩定看到幾次」
                if np.linalg.norm(o['xy'] - xy) < 0.006 and size[0] > o['size'][0] - 0.006:
                    b['seen'] = o['seen'] + 1
            boxes.append(b)
        self.boxes, self.t = boxes, t

    def see_tray(self, blue, depth, K, t):
        P = self.points(blue, depth, K)
        P = P[(P[:, 2] > -0.01) & (P[:, 2] < MAX_TOP) & (np.hypot(P[:, 0], P[:, 1]) > 0.12)]
        if len(P) < 150:
            return
        xy, yaw, size = self.rect(P)
        if size[0] < 0.07:
            return
        # 🧠 手臂擋住一部分時，看到的盒子會「變小」、中心會偏 → 不採用，繼續用上次完整看到的位置
        if self.tray is not None and np.any(size < self.tray['size'] - 0.01):
            return
        new = dict(xy=xy, yaw=yaw, size=size, top=float(np.percentile(P[:, 2], 98)), t=t)
        # 連續兩張差不多才算數（盒子正在被拖動、或畫面剛好切到一半都不採用）
        if self.tray_try is not None and np.linalg.norm(self.tray_try - xy) < 0.02:
            if self.tray is not None:                   # 正方形轉 90° 一樣 → 選跟上次最接近的，格子才不會亂跳
                new['yaw'] = self.tray['yaw'] + wrap(yaw - self.tray['yaw'], math.pi / 2)
            self.tray = new
        self.tray_try = xy

    def in_tray(self, xy, margin=0.0):
        if self.tray is None:
            return False
        d = np.asarray(xy) - self.tray['xy']
        c, s = math.cos(self.tray['yaw']), math.sin(self.tray['yaw'])
        q = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])
        return bool(np.all(np.abs(q) < self.tray['size'] / 2 + margin))


class WristEye:
    """手腕鏡頭（一般彩色鏡頭，沒有深度）：停在方塊上方時，量方塊相對夾爪偏了多少"""

    def __init__(self, arm):
        self.arm, self.shot = arm, None                 # shot = (影像, K, 拍的時間)

    def locate(self, q, box):
        """回傳 (xy, 角度) 或 None。box = 環境相機看到的（用它的高度和大小來核對）"""
        bgr, K, _ = self.shot
        red = Vision.find(bgr)[0]
        n, lab, st, _ = cv2.connectedComponentsWithStats(red)
        p, R, _ = self.arm.fk(q)                        # 鏡頭現在在哪、朝哪
        best = None
        for k in range(1, n):
            x, y, w, h, area = st[k]
            if area < 200 or x <= 1 or y <= 1 or x + w >= red.shape[1] - 1 or y + h >= red.shape[0] - 1:
                continue                                # 太小、或超出畫面（只看到一部分，量不準）
            v, u = np.nonzero(lab == k)
            d = np.stack([(u - K[2]) / K[0], (v - K[5]) / K[4], np.ones(len(u))], axis=1) @ R.T
            P = p + d * ((box['top'] - p[2]) / d[:, 2])[:, None]        # 🧠 視線打到「頂面高度」那個平面的點
            xy, yaw, size = Vision.rect(P)
            if np.any(np.abs(size - box['size']) > 0.01):
                continue
            off = np.linalg.norm(xy - box['xy'])
            if off < 0.05 and (best is None or off < best[0]):
                best = (off, xy, yaw)
        return best and best[1:]


# ---------------------------------------------------------------- 手
class Mover:
    """夾爪一直朝下，追著目標 (x, y, z, 角度) 跑。
    🧠 用「轉角 θ + 離底座多遠 r + 高度 z」移動，不走 x、y 直線：左邊到右邊的直線會太靠近底座，手肘彎不過來
    🧠 漏斗：離目標正上方越遠就飛越高，越對準才降越低 → 平移和下降連在一起，不會停兩次"""

    def __init__(self, arm, speed):
        self.arm, self.k = arm, speed
        self.q = self.goal = None
        p1, R1, _ = arm.fk(START, arm.tool_chain)
        p2, R2, _ = arm.fk(START)
        self.off, self.Rtc = R1.T @ (p2 - p1), R1.T @ R2          # tool0 → 鏡頭（IK 是對鏡頭解的）
        self.near = False                               # True = 夾爪轉到離「現在」最近的方向
        self.rho0 = math.atan2(R1[1, 1], R1[0, 1]) - math.atan2(p1[1], p1[0])   # joint6 = 0 時手指的方向

    def sync(self, q):
        self.q = q.copy()
        p, R, _ = self.arm.fk(q, self.arm.tool_chain)
        self.s = np.array([math.atan2(p[1], p[0]), math.hypot(p[0], p[1]), p[2],
                           math.atan2(R[1, 1], R[0, 1])])         # θ, r, z, 手指方向
        self.v = np.zeros(4)

    def best_yaw(self, yaw, xy, period):
        """方塊轉 90° 一樣 → 挑 joint6 轉最少的那個方向（最多轉 45°）"""
        home = self.s[3] if self.near else self.rho0 + math.atan2(xy[1], xy[0])
        return home + wrap(yaw - home, period)

    def step(self, xy, z, yaw, dt, travel=TRAVEL, k=1.0, vz=0.40):
        """k = 這一段的速度倍率，vz = 垂直最快（公尺/秒）"""
        goal = np.array([math.atan2(xy[1], xy[0]), math.hypot(*xy), z, yaw])
        self.goal, s = goal, self.s
        dist = math.hypot(s[1] * math.cos(s[0]) - xy[0], s[1] * math.sin(s[0]) - xy[1])
        goal[2] = min(max(travel, z), z + 2.5 * max(0.0, dist - 0.004))
        lift = np.clip((s[2] - (CLEAR - 0.02)) / 0.02, 0, 1)      # 還沒抬高 → 不准平移
        if dist < 0.03:
            lift = max(lift, 0.4)                                 # 已經很靠近：允許小幅修正
        r = max(s[1], 0.1)
        vmax = np.array([0.6 / r * lift, 0.45 * lift, vz, 3.0]) * self.k * k
        amax = np.array([2.0 / r, 1.5, 2.0, 12.0]) * self.k * k
        e = goal - s
        e[3] = wrap(e[3])
        # 🧠 v = √(2·a·距離)：剛好能在終點煞停的最快速度
        want = np.sign(e) * np.minimum(vmax, np.sqrt(2 * 0.7 * amax * np.abs(e)))
        want = np.where(np.abs(want * dt) > np.abs(e), e / dt, want)
        self.v += np.clip(want - self.v, -amax * dt, amax * dt)
        new = s + self.v * dt
        q = self.solve(new)
        if q is None:
            self.v[:] = 0
            return False
        dq = q - self.q
        big = np.max(np.abs(dq)) / (JOINT_VEL * self.k * dt)
        if big > 1:                                               # 關節太快 → 這一步走短一點
            new = s + self.v * dt / big
            q = self.solve(new)
            if q is None or np.max(np.abs(q - self.q)) > 3 * JOINT_VEL * self.k * dt:
                self.v[:] = 0
                return False
        self.q, self.s = q, new
        return True

    def solve(self, s):
        p = np.array([s[1] * math.cos(s[0]), s[1] * math.sin(s[0]), s[2]])
        y = np.array([math.cos(s[3]), math.sin(s[3]), 0.0])
        zc = np.array([0.0, 0.0, -1.0])
        R = np.stack([np.cross(y, zc), y, zc], axis=1)            # 手指朝下、開合方向 = y
        pc, Rc = p + R @ self.off, R @ self.Rtc
        q = self.arm.solve(self.q, pc, Rc, n=20)
        got, Rg, _ = self.arm.fk(q)
        if np.linalg.norm(got - pc) > 0.004 or np.linalg.norm(T.rot_vec(Rc @ Rg.T)) > 0.05:
            return None
        return q

    def error(self, q_now, xy, z):
        """真的手臂（不是命令）離目標多遠：水平、垂直"""
        p = self.arm.fk(q_now, self.arm.tool_chain)[0]
        return math.hypot(p[0] - xy[0], p[1] - xy[1]), abs(p[2] - z)


# ---------------------------------------------------------------- 腦
class Worker:
    """狀態機：start → look → pick → grip → lift → place → drop → up → look ..."""
    HOME = (0.24, 0.0, 0.26)                            # 等待的位置：抬高、不擋相機

    def __init__(self, arm, vision, to=None, speed=1.0, log=print, aim=None):
        self.aim, self.result = aim, None               # aim = 只對準不夾的那個方塊；result = 0 對準、3 沒對準、4 到不了
        self.calm, self.q_old = 0.0, None
        self.eye, self.move, self.hand, self.to = vision, Mover(arm, speed), Gripper(), to
        self.wrist = WristEye(arm)
        self.still = 0.0                                # 手臂停穩多久了
        self.state, self.t0, self.log, self.msg = 'start', 0.0, log, ''
        self.fails, self.done, self.placed = [], 0, []
        self.memory = []                                # 最近 3 秒看過的方塊 (位置, 時間)：手臂會擋住相機，不能只看這一張
        self.said, self.blocked = '', 0.0
        self.idle, self.held, self.slot = False, None, None

    def say(self, s):
        self.msg = s
        if s != self.said:
            self.said = s
            self.log(s)

    def go(self, state, t):
        self.state, self.t0 = state, t

    # ---- 選方塊
    def reachable(self, xy):
        return R_MIN < math.hypot(*xy) < R_MAX

    def finished(self, b):
        if self.to is None:
            return self.eye.in_tray(b['xy'])
        return any(np.linalg.norm(b['xy'] - p) < 0.045 for p in self.placed)

    def candidates(self):
        out = []
        for b in self.eye.boxes:
            if b['seen'] < 3 or self.finished(b) or not self.reachable(b['xy']) or b['size'][0] > 0.055:
                continue
            if sum(np.linalg.norm(b['xy'] - f) < 0.015 for f in self.fails) >= 3:   # 同一個地方失敗 3 次 → 先跳過
                continue
            out.append(b)
        here = np.array([self.move.s[1] * math.cos(self.move.s[0]), self.move.s[1] * math.sin(self.move.s[0])])
        return sorted(out, key=lambda b: np.linalg.norm(b['xy'] - here))            # 最近的先夾

    def track(self):
        """方塊被移動了也跟著改目標（手擋住看不到時，用上次的位置）"""
        for b in self.eye.boxes:
            if np.linalg.norm(b['xy'] - self.goal['xy']) < 0.05 and b['size'][0] > self.goal['size'][0] - 0.004 \
                    and not self.finished(b):
                self.goal = b
                return

    # ---- 選放的位置
    def slots(self):
        if self.to is not None:                         # 指定位置：那一點開始，每 9 cm 一個（沿著圓弧排，都碰得到）
            r, a = math.hypot(*self.to), math.atan2(self.to[1], self.to[0])
            return [np.array([r * math.cos(a + k * 0.09 / r), r * math.sin(a + k * 0.09 / r)]) for k in (0, 1, -1, 2, -2, 3, -3)]
        tr = self.eye.tray
        d = tr['size'] / 2 - 0.041                      # 方塊中心離盒子外緣 4.1 cm
        pts = [(i * d[0], j * d[1]) for i in (-1, 1) for j in (-1, 1)] if min(d) > 0.025 else [(0, 0)]
        c, s = math.cos(tr['yaw']), math.sin(tr['yaw'])
        return [tr['xy'] + np.array([c * x - s * y, s * x + c * y]) for x, y in pts]

    def pick_slot(self):
        """空的格子裡，離別的方塊最遠的那格"""
        best, far = None, 0.045
        taken = [xy for xy, _ in self.memory]
        for k, p in enumerate(self.slots()):
            if not self.reachable(p):
                continue
            d = min([np.linalg.norm(o - p) for o in taken] + [1.0])
            if self.to is not None:                     # 指定位置：照順序，第一個空的
                if d > far:
                    return k
            elif d > far + 1e-3:
                best, far = k, d
        return best

    # ---- 每 1/40 秒跑一次。q、f = 手臂、手指現在的角度／位置。回傳 (手臂命令, 手指命令)
    def step(self, q, f, t, dt):
        m, event = self.move, None
        self.memory = [o for o in self.memory if t - o[1] < 3.0 and
                       all(np.linalg.norm(o[0] - b['xy']) > 0.01 for b in self.eye.boxes)] + [(b['xy'], self.eye.t) for b in self.eye.boxes]
        if self.state == 'start':
            if self.aim is not None:
                return self.start_aim(q, f, t, dt)
            if m.q is None:
                m.q = q.copy()
                self.hand.state, self.hand.cmd = 'opening', f.copy()
            self.say('走到起始姿勢...')
            m.q = m.q + np.clip(START - m.q, -0.8 * dt, 0.8 * dt)
            if np.max(np.abs(START - q)) < 0.03:
                m.sync(START)
                self.go('look', t)
            return m.q, self.hand.step(f, 0.0, None, t, dt)[0]

        # 手臂跟不上命令（被卡住、或別的程式也在控制）→ 從現在的位置重新開始，不硬推
        self.blocked = self.blocked + dt if np.max(np.abs(m.q - q)) > 0.35 else 0.0
        if self.blocked > 0.6:
            self.say('手臂被卡住了，重新開始')
            self.blocked, m.q = 0.0, None
            self.go('start', t)
            return q, None

        age = t - self.t0
        if self.state == 'look':
            self.look(t, dt, age)
        elif self.state in ('pick', 'aim', 'down'):
            event = self.approach(q, t, dt, age)
        elif self.state == 'grip':
            if self.hand.state == 'holding':
                self.held = self.held or t
                if t - self.held > 0.15:                # 夾緊一下再抬
                    self.held = None
                    self.go('lift', t)
            elif self.hand.state == 'idle' or age > 5:
                self.fail(t, '沒夾到，再試一次')
        elif self.state in ('lift', 'place'):
            if self.hand.state != 'holding':
                self.fail(t, '掉了，重新找')
            elif self.state == 'lift':
                self.say('夾到了，抬起來')
                m.step(self.goal['xy'], TRAVEL, m.s[3], dt)
                if m.s[2] > CLEAR:
                    self.slot = None
                    self.go('place', t)
            else:
                event = self.place(q, t, dt)
        elif self.state == 'drop':
            if age > 0.35:
                self.go('up', t)
        elif self.state == 'up':
            m.step(self.spot, TRAVEL, m.s[3], dt)
            if m.s[2] > CLEAR:
                self.hand.OPEN = Gripper.OPEN           # 抬高了才全開，不會撞到隔壁
                event = 'open'
                self.done += 1
                self.placed.append(self.spot)
                self.memory.append((self.spot, t))
                self.say(f'放好了（共 {self.done} 個）')
                self.go('look', t)
        elif self.state == 'recover':
            m.step(self.back, TRAVEL, m.s[3], dt)
            if m.s[2] > CLEAR and age > 0.8:
                self.go('look', t)
        cmd, _ = self.hand.step(f, 0.0, event, t, dt)
        return m.q, cmd

    def start_aim(self, q, f, t, dt):
        """示教器已經用 MoveIt 走到方塊上方 → 等手臂停下來，從現在的姿勢直接接手"""
        moving = self.q_old is None or np.max(np.abs(q - self.q_old)) > 0.002
        self.q_old, self.calm = q.copy(), 0.0 if moving else self.calm + dt
        if self.calm > 0.2:
            tilt = self.move.arm.fk(q, self.move.arm.tool_chain)[1][2, 2]
            if tilt > -math.cos(math.radians(5)):
                self.say('夾爪沒有朝下，先用「走過去」到方塊上方')
                self.finish(4)
            else:
                self.move.near = True
                self.move.sync(q)
                self.goal = self.aim
                self.hand.state, self.hand.cmd = 'opening', f.copy()
                self.say('張開夾爪、手腕鏡頭對準中...')
                self.go('pick', t)
        return q, None

    def finish(self, code):
        self.result = code
        self.idle = True

    def approach(self, q, t, dt, age):
        """pick：飛到正上方 → aim：停穩、手腕鏡頭對準 → down：垂直往下"""
        m = self.move
        if self.state == 'pick':
            self.track()                                # 還沒到上方：環境相機看得到，跟著它
        b = self.goal
        z = max(0.02, b['top'] - 0.02) if self.state == 'down' else b['top'] + HOVER - 0.04
        yaw = m.best_yaw(b['yaw'], b['xy'], math.pi / 2 if b['size'][1] < 0.052 else math.pi)
        ok = m.step(b['xy'], z, yaw, dt, vz=0.15 if self.state == 'down' else 0.40)
        exy, ez = m.error(q, b['xy'], z)                # 看「真的手臂」在哪，不是命令在哪
        there = ok and exy < 0.004 and ez < 0.005 and abs(wrap(m.s[3] - yaw)) < 0.05
        self.still = self.still + dt if there else 0.0
        if age > (3 if self.state == 'down' else 6) or not ok and age > 1:
            if self.aim is not None:
                self.say('到不了這個方塊的正上方')
                return self.finish(4)
            self.fail(t, '被擋住，降不下去' if self.state == 'down' and ok else '到不了這個方塊')
        elif self.state == 'pick' and self.still > 0.1:
            self.aims = 0
            self.go('aim', t)
        elif self.state == 'aim':
            shot = self.wrist.shot
            if self.still > 0.05 and shot is not None and shot[2] > max(self.t0, t - self.still) + 0.02:
                got = self.wrist.locate(q, b)
                self.wrist.shot = None                  # 一張只用一次
                if got is not None:
                    off = np.linalg.norm(got[0] - b['xy'])
                    self.goal = dict(b, xy=got[0], yaw=got[1])
                    self.aims += 1
                    if self.aim is not None:
                        if off < 0.003 and self.hand.state != 'opening':
                            self.say(f'對準了，可以夾了：({got[0][0]:.3f}, {got[0][1]:.3f})')
                            self.finish(0)
                    elif off < 0.003 or self.aims >= 4:   # 對準了
                        self.say('對準了，往下夾')
                        self.go('down', t)
            if self.aim is not None and age > 3 and self.result is None:
                self.say('手腕鏡頭沒看到方塊，停在上方（沒有對準）')
                self.finish(3)
            elif self.aim is None and self.state == 'aim' and age > 1.5:
                self.say('手腕鏡頭看不到方塊，用環境相機的位置夾')
                self.go('down', t)
        elif self.state == 'down' and self.still > 0.05:
            self.say('夾取中')
            self.go('grip', t)
            return 'grip'
        return None

    def look(self, t, dt, age):
        m = self.move
        fresh = t - self.eye.t < 0.5
        c = self.candidates() if fresh else []
        full = False
        if not fresh and age > 1:
            self.say('沒有相機畫面（Gazebo 開了嗎？）')
        elif c and self.to is None and self.eye.tray is None:
            self.say('有方塊，但找不到藍色盒子 → 控制台按「放盒子」')
        elif c and self.pick_slot() is None:            # 先確認有地方放才去夾，不要夾著東西停在半空
            self.say('盒子滿了，或在碰不到的地方：清空或移動盒子，我會繼續')
            full = True
        elif c:
            self.goal = c[0]
            self.say(f'去夾方塊 ({c[0]["xy"][0]:.2f}, {c[0]["xy"][1]:.2f})')
            self.go('pick', t)
            return
        if age > 0.25:                                  # 手臂可能擋住方塊 → 退到旁邊再看清楚
            m.step(self.HOME[:2], self.HOME[2], m.best_yaw(m.s[3], self.HOME[:2], math.pi / 2), dt, travel=self.HOME[2])
        if fresh and full and age > 2.5:
            self.idle = True
        elif fresh and not c and age > 2.5:
            left = [b for b in self.eye.boxes if b['seen'] > 5 and not self.finished(b)]
            self.say(f'還有 {len(left)} 個夾不到（太遠、太近或太大）' if left else '全部放好了，等新的方塊...')
            self.idle = True
        else:
            self.idle = False

    def place(self, q, t, dt):
        m, eye = self.move, self.eye
        home = lambda: m.step(self.HOME[:2], self.HOME[2], m.best_yaw(m.s[3], self.HOME[:2], math.pi / 2), dt, travel=self.HOME[2])
        if self.slot is None:
            self.slot = self.pick_slot()
            if self.slot is None:
                self.say('盒子滿了，或在碰不到的地方：移動盒子我會繼續')
                home()
                return None
        p = self.slots()[self.slot]
        far = math.hypot(m.s[1] * math.cos(m.s[0]) - p[0], m.s[1] * math.sin(m.s[0]) - p[1])
        if self.to is None and far > 0.12 and t - eye.tray['t'] > 1.0:
            self.say('盒子不見了，找找看...')
            home()
            return None
        if not self.reachable(p):
            self.slot = None
            return None
        self.say('放進盒子' if self.to is None else '放到指定位置')
        half = max(0.02, self.goal['top'] - 0.02)       # 夾取點離方塊底部多高
        if self.to is None:
            z = eye.tray['top'] + TOOL_TO_TIP + 0.004   # 指尖剛好在盒子邊緣上面，放開不會撞到盒子
            yaw = eye.tray['yaw']
        else:
            z, yaw = half + 0.002, m.rho0 + math.atan2(p[1], p[0])
        yaw = m.best_yaw(yaw, p, math.pi / 2)
        ok = m.step(p, z, yaw, dt, k=0.8)               # 夾著東西走慢一點
        exy, ez = m.error(q, p, z)
        if ok and exy < 0.008 and ez < 0.006 and abs(wrap(m.s[3] - yaw)) < 0.08:
            self.spot = p
            self.hand.OPEN = min(Gripper.OPEN, self.goal['size'][0] / 2 + 0.005)    # 只開一點點就放得開
            self.go('drop', t)
            return 'open'
        if not ok:
            self.slot = None
        return None

    def fail(self, t, why):
        self.say(why)
        self.fails = (self.fails + [self.goal['xy'].copy()])[-20:]
        self.hand.OPEN = Gripper.OPEN
        self.hand.state, self.hand.cmd = 'opening', np.array([0.0, 0.0]) if self.hand.cmd is None else self.hand.cmd
        self.held = None
        m = self.move
        m.v[:] = 0
        self.back = np.array([m.s[1] * math.cos(m.s[0]), m.s[1] * math.sin(m.s[0])])    # 原地抬高
        self.go('recover', t)


# ---------------------------------------------------------------- 畫面
STATE_EN = {'start': 'START', 'look': 'LOOK', 'pick': 'GO TO BOX', 'aim': 'AIM (WRIST CAM)', 'down': 'DOWN', 'grip': 'GRIP', 'lift': 'LIFT', 'place': 'TO TRAY',
            'drop': 'RELEASE', 'up': 'UP', 'recover': 'RETRY'}


def draw(bgr, eye, w, K):
    """相機畫面 + 看到什麼（putText 只能寫英文，中文看終端機）"""
    k = 2
    img = cv2.resize(bgr, None, fx=k, fy=k, interpolation=cv2.INTER_LINEAR)

    def px(x, y, z):
        c = eye.R.T @ (np.array([x, y, z]) - eye.p)
        return int(k * (K[0] * c[0] / c[2] + K[2])), int(k * (K[4] * c[1] / c[2] + K[5]))
    if eye.tray is not None:
        tr = eye.tray
        c, s = math.cos(tr['yaw']), math.sin(tr['yaw'])
        a, b = tr['size'] / 2
        pts = [px(tr['xy'][0] + c * i - s * j, tr['xy'][1] + s * i + c * j, tr['top'])
               for i, j in ((a, b), (a, -b), (-a, -b), (-a, b))]
        cv2.polylines(img, [np.array(pts)], True, (255, 200, 0), 2, cv2.LINE_AA)
        cv2.putText(img, 'TRAY' if w.to is None else 'TRAY (not used)', pts[1], cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 200, 0), 2, cv2.LINE_AA)
    for b in eye.boxes:
        x, y, bw, bh = [k * v for v in b['uv']]
        col = (120, 220, 120) if w.finished(b) else (0, 255, 255)
        cv2.rectangle(img, (x, y), (x + bw, y + bh), col, 1)
    if w.state in ('pick', 'aim', 'down', 'grip'):
        cv2.drawMarker(img, px(*w.goal['xy'], w.goal['top']), (0, 255, 0), cv2.MARKER_CROSS, 30, 2)
    elif w.state in ('place', 'drop') and w.slot is not None:
        cv2.drawMarker(img, px(*w.slots()[w.slot], 0.02), (0, 255, 0), cv2.MARKER_CROSS, 30, 2)
    cv2.rectangle(img, (0, 0), (img.shape[1], 34), (40, 40, 40), -1)
    mode = 'TRAY' if w.to is None else f'POINT {w.to[0]:.2f},{w.to[1]:.2f}'
    state = 'TO POINT' if w.state == 'place' and w.to is not None else STATE_EN.get(w.state, '')
    cv2.putText(img, f'[{mode}] {state}  done {w.done}', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    return img


def to_array(m):
    """ROS Image → numpy（不用 cv_bridge）"""
    if m.encoding == '32FC1':
        return np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.step // 4)[:, :m.width]
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return a[:, :, ::-1].copy() if m.encoding == 'rgb8' else a


# ---------------------------------------------------------------- ROS
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--to', help='放到指定位置 x,y（公尺），例如 0.30,-0.15')
    ap.add_argument('--once', action='store_true')
    ap.add_argument('--aim', help='只到準備夾的位置：x,y,頂面高（公尺）,角度（rad）')
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--no-window', action='store_true')
    ap.add_argument('--debug', action='store_true', help='印出每一步想去哪、實際在哪（除錯用）')
    a = ap.parse_args()
    to = None
    if a.to:
        try:
            to = np.array([float(v) for v in a.to.replace('，', ',').split(',')])
            assert len(to) == 2
        except (ValueError, AssertionError):
            raise SystemExit('--to 要寫成 x,y，例如 --to=0.30,-0.15')
        if not R_MIN < math.hypot(*to) < R_MAX:
            raise SystemExit(f'({to[0]}, {to[1]}) 碰不到：離底座要 {R_MIN}～{R_MAX} 公尺，現在是 {math.hypot(*to):.2f}')
    speed = min(max(a.speed, 0.2), 1.5)
    aim = None
    if a.aim:
        try:
            x, y, top, yaw = [float(v) for v in a.aim.split(',')]
        except ValueError:
            raise SystemExit('--aim 要寫成 x,y,頂面高,角度，例如 --aim=0.30,0.05,0.04,0.3')
        aim = dict(xy=np.array([x, y]), top=top, yaw=yaw, size=np.array([0.04, 0.04]), seen=9)

    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    eye = Vision(T.URDF)
    w = Worker(Arm(T.URDF), eye, to, speed, log=lambda s: print(s, flush=True), aim=aim)
    rclpy.init()
    node = Node('pick_place')
    now, cam = {}, {'K': None, 'depth': {}, 'bgr': None, 'color': {}}
    fingers = ['finger_left_joint', 'finger_right_joint']
    pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
    grip_pub = node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 1)

    def pair(kind, m):
        """🧠 彩色和深度要是「同一瞬間」拍的才能配：手臂在動，錯開一張就會把夾著的方塊看成在桌上"""
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        cam[kind][key] = m
        if cam['K'] is not None and key in cam['color'] and key in cam['depth']:
            cam['bgr'] = to_array(cam['color'][key])
            eye.update(cam['bgr'], to_array(cam['depth'][key]), cam['K'], key[0] + key[1] * 1e-9)
            cam['color'].clear()
            cam['depth'].clear()
        for old in list(cam[kind])[:-5]:
            del cam[kind][old]

    node.create_subscription(CameraInfo, '/camera/camera_info', lambda m: cam.update(K=list(m.k)), 10)
    node.create_subscription(Image, '/camera/image', lambda m: pair('color', m), qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/depth_image', lambda m: pair('depth', m), qos_profile_sensor_data)
    wrist = {'K': None}

    def on_wrist(m):
        if wrist['K'] is not None and w.state == 'aim':
            w.wrist.shot = (to_array(m), wrist['K'], m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    node.create_subscription(CameraInfo, '/wrist_camera/camera_info', lambda m: wrist.update(K=list(m.k)), 10)
    node.create_subscription(Image, '/wrist_camera/image', on_wrist, qos_profile_sensor_data)
    last = {'t': None}

    def send(p, names, q, ms):
        m = JointTrajectory(joint_names=names)
        pt = JointTrajectoryPoint(positions=[float(v) for v in q])
        pt.time_from_start.nanosec = ms * 1_000_000
        m.points = [pt]
        p.publish(m)

    def on_joints(m):
        """🧠 用「模擬時間」（訊息上的時間）不用手錶的時間：Gazebo 常常只有 0.3～0.6 倍速，
        照手錶的時間送命令，手臂會一直落後，程式就以為它卡住了、或手指停了"""
        now.update(zip(m.name, m.position))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if last['t'] is None or t < last['t']:          # 第一筆，或 Gazebo 重開（時間歸零）
            last['t'] = t
        if t - last['t'] >= 1 / RATE - 1e-6:
            dt, last['t'] = min(t - last['t'], 0.05), t
            tick(t, dt)

    def tick(t, dt):
        if w.move.q is None and node.get_node_names().count('pick_place') > 1:
            w.say('已經有另一支自動夾放在跑，兩支會搶手臂 → 關掉那支，我會自動開始')
            return
        if w.move.q is None and 'phone_teleop' in node.get_node_names():    # 兩支會搶手臂
            w.say('手機遙控還開著 → 先關掉它（那一頁按 Ctrl+C），我會自動開始')
            return
        if not all(j in now for j in JOINTS + fingers):
            w.say('/joint_states 裡沒有手指：臨時夾爪裝了嗎？')
            return
        q, g = w.step(np.array([now[j] for j in JOINTS]), np.array([now[f] for f in fingers]), t, dt)
        send(pub, JOINTS, q, 40)
        if a.debug and w.move.q is not None and hasattr(w.move, 's'):
            p = w.move.arm.fk(np.array([now[j] for j in JOINTS]), w.move.arm.tool_chain)[0]
            tr = eye.tray
            print('#', f'{t:.2f}', w.state, 'cmd', w.move.s.round(3), 'goal', None if w.move.goal is None else w.move.goal.round(3), 'real', p.round(3),
                  'tray', None if tr is None else (tr['xy'].round(3), round(tr['yaw'], 2), tr['size'].round(3)), w.slot, 'f', round(now[fingers[0]], 4), round(now[fingers[1]], 4), None if g is None else np.round(g, 4), flush=True)
        if g is not None:
            send(grip_pub, fingers, g, 50)
        if aim is not None and w.result is not None:
            last['stop'] = True
        elif a.once and w.idle:
            print(f'完成，共放好 {w.done} 個', flush=True)
            last['stop'] = True

    node.create_subscription(JointState, '/joint_states', on_joints, 10)
    node.create_timer(3.0, lambda: last['t'] is None and w.say('等 /joint_states（Gazebo 開了嗎？）'))
    if not a.no_window:
        def show():
            if cam['bgr'] is not None:
                cv2.imshow('pick and place', draw(cam['bgr'], eye, w, cam['K']))
                cv2.waitKey(1)
        node.create_timer(0.1, show)
    print('自動夾放：Ctrl+C 結束\n模式：' + ('只對準，不往下夾' if aim is not None else '放進藍色盒子' if to is None else f'放到指定位置 ({to[0]}, {to[1]})，不管盒子在哪'), flush=True)
    try:
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        while rclpy.ok() and 'stop' not in last:
            ex.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return w.result or 0


if __name__ == '__main__':
    raise SystemExit(main())
