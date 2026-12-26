#!/usr/bin/env python3
"""手機遙控：手機怎麼動，Gazebo 的 r005 手腕鏡頭就怎麼動（12/26）

手機（ZIG SIM，UDP + JSON，port 50000）：打開 Quaternion 和 2D Touch，頻率 30 或 60
電腦：Gazebo + MoveIt 開著 → python3 phone_teleop.py

操作（12/26 第三版，作者的想法：像 LeRobot 的主從手臂，手機 = 手臂的最後一節）
  手機背面朝哪，夾爪就朝哪。手機平放（背面朝下、頂端朝前）= 夾爪朝下，這是基準
  一指按住 = 連上。手機轉多少，夾爪就轉多少（1:1，以手腕為支點）
             同時手指滑 → 夾爪往畫面的上下左右移
  兩指按住 = 方向鎖住，往上滑 → 夾爪往它朝的方向伸出去，往下滑 → 縮回來
  三指按住 = 夾爪慢慢轉回朝下（亂掉的時候用；手機也放平再重新按）
  放開     = 停住。按下的那一刻，手機現在的角度 = 夾爪現在的角度，不會跳
  走不到的地方就不動，等手機回到走得到的角度再繼續

參數
  --no-window  不要開對照視窗
  --here       不要先走到起始姿勢，從現在的姿勢開始
  --no-touch   沒有觸控資料時用：收到資料就一直同步（沒有致能鍵，小心）
  --arkit      ZIG SIM PRO：用 ARKit 的位置，手機真的移動多少、鏡頭就移動多少（還沒實測）
  --invert     轉的方向整個相反時加這個
  --scale 1.5  手指滑動的移動倍率（預設 1）
  --speed 1.5  整體速度倍率（預設 1，覺得慢再加）

⚠️ 只給模擬用：直接送關節命令，不經過 MoveIt，所以不會避開障礙物。
   有做的保護：致能鍵、關節限速、關節極限、不會壓到地面、手機斷線就停
"""
import argparse
import json
import math
import os
import socket
import time
import xml.etree.ElementTree as ET

import numpy as np

PORT = 50000
URDF = os.path.expanduser('~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
CAM = 'wrist_camera_optical'
RATE = 40.0             # 每秒送幾次命令
# 起始姿勢：鏡頭朝下看桌面。跟「夾爪朝下」差在 joint6：那邊是 -179°，剛好貼著極限，往一邊就轉不動；
# 這裡放 0°（正中間，左右都能轉），而且鏡頭畫面的「上」= 手臂正前方
START = np.array([0.0, -0.255, -1.45, 0.0, -1.4366, 0.0])
START_VEL = 0.5         # 走去起始姿勢時的速度
MAX_VEL = 0.9           # 每個關節最快幾 rad/s（約 50°/s）：慢一點才不會過頭
STALE = 0.4             # 幾秒沒收到手機資料就當斷線
SLIDE = np.array([0.055, 0.11])  # 手指從螢幕中間滑到邊邊（寬、高）= 移動幾公尺，大約是手指實際距離的 1.5 倍
PUSH = 0.10             # 兩指往上滑半個螢幕 = 伸出去幾公尺
DEADZONE = 0.06         # 手指小抖動不算拖曳
FLOOR = 0.03            # 夾取點、手腕離地至少幾公尺
SMOOTH = 0.25           # 低通濾波：1 = 不濾，越小越穩但越慢


# ---------------------------------------------------------------- 四元數、旋轉
def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axis_R(a, t):
    a = np.asarray(a, float)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def rot_vec(R):
    """旋轉矩陣 → 轉軸 × 角度（0～180° 都能用）"""
    c = np.clip((np.trace(R) - 1) / 2, -1, 1)
    t = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if t < 1e-6:
        return v / 2
    if t > math.pi - 1e-3:                              # 接近 180°：反對稱部分是 0，改從對稱部分拿軸
        M = (R + np.eye(3)) / 2
        k = int(np.argmax(np.diag(M)))
        return M[k] / np.linalg.norm(M[k]) * t
    return v * t / (2 * math.sin(t))


def rot_exp(v):
    t = np.linalg.norm(v)
    return np.eye(3) if t < 1e-9 else axis_R(v / t, t)


# ---------------------------------------------------------------- 手臂
class Arm:
    """🧠 從 URDF 讀關節鏈：FK（一節一節乘下去）、Jacobian、阻尼最小平方 IK"""

    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        fov = [x.findtext('.//horizontal_fov') for x in root.iter('sensor') if x.get('name') == 'wrist_camera']
        self.fov = float(fov[0]) if fov else 1.1        # 手腕鏡頭的水平視角（畫落點要用）
        if CAM not in by_child:
            raise SystemExit(f'URDF 沒有 {CAM}：先裝臨時夾爪＋手腕鏡頭（r005_夾爪_1226）')
        self.cam_chain = self.chain(by_child, CAM)
        self.tool_chain = self.chain(by_child, 'tool0')
        lim = {j.get('name'): j.find('limit') for j in by_child.values()}
        self.lo = np.array([float(lim[j].get('lower')) for j in JOINTS]) + 0.02
        self.hi = np.array([float(lim[j].get('upper')) for j in JOINTS]) - 0.02

    @staticmethod
    def chain(by_child, link):
        out = []
        while link in by_child:
            j = by_child[link]
            o = j.find('origin')
            r, p, y = [float(v) for v in o.get('rpy', '0 0 0').split()]
            R = axis_R([0, 0, 1], y) @ axis_R([0, 1, 0], p) @ axis_R([1, 0, 0], r)
            ax = [float(v) for v in j.find('axis').get('xyz').split()] if j.find('axis') is not None else None
            out.append((j.get('name'), R, np.array([float(v) for v in o.get('xyz', '0 0 0').split()]), ax))
            link = j.find('parent').get('link')
        return out[::-1]

    def fk(self, q, chain=None):
        """回傳 末端位置、末端旋轉、每個關節的 (軸, 位置)（都是 world 座標）"""
        R, p, axes = np.eye(3), np.zeros(3), []
        for name, R0, p0, ax in chain or self.cam_chain:
            p = p + R @ p0
            R = R @ R0
            if name in JOINTS:
                axes.append((R @ np.array(ax), p))
                R = R @ axis_R(ax, q[JOINTS.index(name)])
        return p, R, axes

    def solve(self, q, p_goal, R_goal, n=12):
        q = q.copy()
        for _ in range(n):
            p, R, axes = self.fk(q)
            e = np.concatenate([p_goal - p, 0.15 * rot_vec(R_goal @ R.T)])   # 0.15：1 rad 的誤差當成 15 cm
            if np.linalg.norm(e) < 1e-4:
                break
            # 🧠 Jacobian：關節轉一點點，末端移動 = 軸 × (末端 − 關節位置)，末端轉動 = 軸
            J = np.array([np.concatenate([np.cross(a, p - c), 0.15 * a]) for a, c in axes]).T
            # 🧠 阻尼最小平方：靠近奇異點（例如手臂伸直）時不會算出超大的角度
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.3, 0.3), self.lo, self.hi)
        return q

    def wrist(self, q):
        """手腕中心（joint5）的位置：轉夾爪時用它當支點，前面的大關節幾乎不用動"""
        return self.fk(q)[2][4][1]

    def lowest(self, q):
        """夾取點、手腕（joint5）最低的高度"""
        tool, _, axes = self.fk(q, self.tool_chain)
        return min(tool[2], axes[4][1][2])


# ---------------------------------------------------------------- 手機
def xyz(v, n):
    if isinstance(v, dict):
        v = [v.get(k) for k in 'xyzw'[:n]]
    if isinstance(v, (list, tuple)) and len(v) >= n and all(isinstance(a, (int, float)) for a in v[:n]):
        return np.array(v[:n], float)
    return None


class Phone:
    def __init__(self, port=PORT, arkit=False):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('0.0.0.0', port))
        self.s.setblocking(False)
        self.arkit = arkit
        self.t = 0.0                                    # 上次收到的時間
        self.n = 0
        self.q = self.pos = None
        self.touch = []                                 # [(x, y), ...]
        self.has_touch = False                          # 資料裡有沒有觸控欄位
        self.raw = None
        self.touch_seen = False

    def poll(self):
        while True:
            try:
                data, _ = self.s.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                return
            try:
                d = json.loads(data)['sensordata']
            except (ValueError, KeyError, TypeError):
                continue
            if self.raw is None:
                self.raw = data.decode(errors='replace')
                print('第一筆原始資料：\n' + self.raw + '\n', flush=True)
            self.parse(d)

    def parse(self, d):
        ark = d.get('arkit') or {}
        q = xyz(ark.get('rotation') if self.arkit else d.get('quaternion'), 4)
        if q is None or np.linalg.norm(q) < 0.5:        # 沒有、或全 0（剛開始那筆）
            return
        self.q = q / np.linalg.norm(q)
        self.pos = xyz(ark.get('position'), 3) if self.arkit else None
        self.t = time.time()
        self.n += 1
        self.touch = []
        for k, v in d.items():
            if 'touch' in k.lower():
                self.has_touch = True
                for one in (v if isinstance(v, list) else [v]):
                    p = xyz(one, 2)
                    if p is not None:
                        if not self.touch_seen:
                            self.touch_seen = True
                            print(f'第一筆觸控資料：{k} = {v}', flush=True)
                        self.touch.append(p)


# ---------------------------------------------------------------- 遙控
# 🧠 軸對應：手機 x 右、y 上、z 朝你（螢幕外）；相機 optical 是 x 右、y 下、z 往前看
#    所以手機座標 → 相機座標 = 繞 x 軸轉 180°
PHONE_TO_CAM = np.diag([1.0, -1.0, -1.0])


class Teleop:
    def __init__(self, arm, a):
        self.arm, self.a = arm, a
        self.q = None                                   # 現在命令的關節角
        self.on = False
        self.going = not a.here                         # 一開始先慢慢走到 START
        self.fingers = 0
        self.msg = ''
        self.edge = False
        self.R_down = arm.fk(START)[1]

    def zero(self, ph):
        """連上的那一刻：手機現在的角度 = 夾爪現在的角度"""
        pc, self.R0, _ = self.arm.fk(self.q)
        self.w0 = self.arm.wrist(self.q)                # 手腕在哪（world）
        self.v = self.R0.T @ (pc - self.w0)             # 手腕 → 鏡頭（夾爪自己的座標，固定不變）
        self.tool0 = self.arm.fk(self.q, self.arm.tool_chain)[0]
        self.Rq0, self.pos0 = quat_R(ph.q), ph.pos
        self.t0 = np.mean(ph.touch, axis=0) if ph.touch else None
        self.r_f, self.m_f = np.zeros(3), np.zeros(2)
        self.w_ok, self.R_ok = self.w0.copy(), self.R0.copy()      # 最後一個走得到的目標

    def step(self, ph, q_now, dt):
        """回傳要送的關節角；None = 不用送"""
        if self.going:
            if self.q is None:
                self.q = q_now.copy()
            dq = START - self.q
            big = np.max(np.abs(dq))
            if big < 0.005 and np.max(np.abs(START - q_now)) < 0.05:
                self.going = False
                return self.q
            self.q = self.q + dq * min(1.0, START_VEL * dt / max(big, 1e-9))
            self.msg = '先慢慢走到起始姿勢（鏡頭朝下）...'
            return self.q
        fresh = ph.q is not None and time.time() - ph.t < STALE
        n = len(ph.touch) if not self.a.no_touch else 1
        want = fresh and n > 0
        if not want:
            was, self.on = self.on, False
            self.msg = '手機沒資料' if not fresh else '手指按住手機螢幕 = 開始同步' + ('' if ph.has_touch else '（按了沒反應：ZIG SIM 要打開 2D Touch）')
            return self.q if was else None              # 放開的那一刻：停在現在的位置
        if not self.on or n != self.fingers:            # 剛按下、或手指數量變了 → 重新歸零，不會跳
            if not self.on:
                self.q = np.clip(q_now, self.arm.lo, self.arm.hi)
            self.on, self.fingers = True, n
            self.zero(ph)

        # ① 夾爪要朝哪
        if n >= 3:
            rv = rot_vec(self.R0.T @ self.R_down)       # 三指：轉回朝下
        elif n == 2:
            rv = np.zeros(3)                            # 兩指：方向鎖住
        else:
            # 🧠 r = q0⁻¹ ⊗ q（你 12/18 推的）換到鏡頭的軸：r_cam = C r Cᵀ，目標 g = g0 ⊗ r_cam
            r = self.Rq0.T @ quat_R(ph.q)
            rv = PHONE_TO_CAM @ rot_vec(r.T if self.a.invert else r)
        if np.linalg.norm(rv - self.r_f) > math.pi:     # 轉過 180° 時同一個角度有兩種寫法，直接跟上不要繞一圈
            self.r_f = rv
        self.r_f += SMOOTH * (rv - self.r_f)
        R = self.R0 @ rot_exp(self.r_f)

        # ② 手腕要到哪：這一格手指又滑了多少，就往夾爪現在的上下左右（或前後）移多少
        old = self.m_f.copy()
        if ph.touch and self.t0 is not None:
            m = np.mean(ph.touch, axis=0) - self.t0
            size = np.linalg.norm(m)
            m = m * max(0.0, size - DEADZONE) / max(size, 1e-9)    # 只是按著、手指微微晃 → 不算滑
            self.m_f += SMOOTH * (m - self.m_f)
        dx, dy = (self.m_f - old) * self.a.scale
        if self.a.flip_y:
            dy = -dy
        move = {1: [dx * SLIDE[0], -dy * SLIDE[1], 0], 2: [0, 0, dy * PUSH]}.get(n, [0, 0, 0])   # 鏡頭座標：右、下、前
        w = self.w_ok + R @ np.array(move)
        if ph.pos is not None and self.pos0 is not None:           # ZIG SIM PRO：手機真的移動多少就多少
            w = self.w0 + self.R0 @ PHONE_TO_CAM @ self.Rq0.T @ (ph.pos - self.pos0) * self.a.scale

        # ③ 走得到才走。走不到 → 只轉、只移，再不行就停在原地
        edge = True
        for w_try, R_try in ((w, R), (self.w_ok, R), (w, self.R_ok), (self.w_ok, self.R_ok)):
            goal = self.arm.solve(self.q, w_try + R_try @ self.v, R_try)
            p, Rs, _ = self.arm.fk(goal)
            if np.linalg.norm(p - w_try - R_try @ self.v) < 0.006 and np.linalg.norm(rot_vec(R_try @ Rs.T)) < 0.05 \
                    and self.arm.lowest(goal) >= FLOOR and np.max(np.abs(goal - self.q)) < 1.5:
                edge = w_try is not w or R_try is not R
                self.w_ok, self.R_ok = w_try, R_try
                break
        else:
            goal = self.q
        dq = goal - self.q
        big = np.max(np.abs(dq))
        dq *= min(1.0, MAX_VEL * self.a.speed * dt / big) if big > 1e-9 else 1.0     # 限速：最快的關節剛好 MAX_VEL
        new = self.q + dq
        low = self.arm.lowest(new)
        lag = math.degrees(np.max(np.abs(self.q - q_now)))             # Gazebo 裡的手臂落後命令幾度
        self.edge = edge
        self.msg = {1: '同步中', 2: '前後移動'}.get(n, '轉回朝下') + ('（走不到，停住）' if edge else '') + f'  手臂落後 {lag:.0f}°'
        if low < FLOOR and low < self.arm.lowest(self.q):
            self.msg = '太靠近地面，停住（往上移）'
            return self.q
        self.q = new
        return new


# ---------------------------------------------------------------- 對照視窗
class Window:
    """左：手腕鏡頭（黃十字 = 夾爪現在指著桌面的哪裡）；右：從上往下看的地圖（上 = 手臂前方）"""
    W, H = 480, 360
    M = 700                                             # 地圖 1 公尺幾個像素

    def __init__(self, arm):
        import cv2
        self.cv2, self.arm = cv2, arm
        try:
            from PIL import Image, ImageDraw, ImageFont
            self.pil = Image, ImageDraw
            self.font = {n: ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', n) for n in (18, 30)}
        except (ImportError, OSError):
            self.pil = None                             # 沒有 PIL 或中文字型 → 用英文
        self.zone = self.reachable()
        self.base, self.label, self.words_img = None, None, (None, None)

    def reachable(self):
        """鏡頭朝下、起始高度時走得到的格子（只算一次）"""
        p0, R0, _ = self.arm.fk(START)
        off = self.arm.fk(START, self.arm.tool_chain)[0] - p0
        ok = []
        for x in np.arange(0.08, 0.48, 0.02):
            for y in np.arange(-0.34, 0.341, 0.02):
                goal = np.array([x, y, p0[2]])
                seed = START.copy()
                seed[0] = math.atan2(y, x)
                seed[5] = seed[0]
                p, R, _ = self.arm.fk(self.arm.solve(seed, goal, R0))
                if np.linalg.norm(p - goal) < 0.005 and np.linalg.norm(rot_vec(R0 @ R.T)) < 0.05:
                    ok.append((x + off[0], y + off[1]))
        return ok

    def xy(self, x, y):                                 # 桌面座標 → 地圖像素（上 = +x、左 = +y）
        return int(self.W + self.W / 2 - y * self.M), int(self.H - 25 - x * self.M)

    def static(self):
        """不會變的部分（地圖底、方向文字）只畫一次：中文字畫很慢，每張都畫會拖到控制"""
        cv2, W, H = self.cv2, self.W, self.H
        img = np.full((H + 60, W * 2, 3), 30, np.uint8)
        for x, y in self.zone:                          # 走得到的範圍
            u, v = self.xy(x, y)
            cv2.rectangle(img, (u - 7, v - 7), (u + 7, v + 7), (70, 60, 45), -1)
        cv2.circle(img, self.xy(0, 0), 14, (160, 160, 160), -1)                      # 底座
        text = [('從上面看（上 = 前）', 'top view (up = forward)', (W + 10, 8), 18, (255, 255, 255))]
        left = [('手腕鏡頭', 'wrist camera', (10, 8), 18, (255, 255, 255))]
        for zh, en, (cx, cy) in (('前', 'F', (W // 2 - 9, 30)), ('後', 'B', (W // 2 - 9, H - 28)), ('左', 'L', (8, H // 2 - 12)), ('右', 'R', (W - 28, H // 2 - 12))):
            left.append(({'前': '上', '後': '下'}.get(zh, zh), {'F': 'U', 'B': 'D'}.get(en, en), (cx, cy), 18, (0, 255, 255)))
            text.append((zh, en, (cx + W, cy), 18, (0, 255, 255)))
        self.base = self.put(img, text)
        lay = self.put(np.full((H, W, 3), 1, np.uint8), left)                        # 1 = 透明
        self.label = lay, (lay != 1).any(axis=2)

    def draw(self, cam, q, tele, boxes):
        cv2, W, H = self.cv2, self.W, self.H
        if self.base is None:
            self.static()
        img = self.base.copy()
        if cam is not None:
            img[:H, :W] = cv2.resize(cam, (W, H))
        img[:H, :W][self.label[1]] = self.label[0][self.label[1]]
        for x, y in boxes:
            u, v = self.xy(x, y)
            cv2.rectangle(img, (u - 14, v - 14), (u + 14, v + 14), (60, 60, 230), -1)
        if q is not None:
            tool = self.arm.fk(q, self.arm.tool_chain)[0]
            pc, Rc, _ = self.arm.fk(q)
            look = Rc[:, 2]                                                          # 夾爪朝的方向
            far = min((tool[2] - 0.04) / -look[2], 0.4) if look[2] < -0.1 else 0.4   # 沿著它走多遠碰到桌面
            c = Rc.T @ (tool + look * max(far, 0) - pc)                              # 夾爪指著的點 → 相機座標
            if c[2] > 0.02:                                                          # 🧠 針孔投影：u = f·x/z
                f = W / 2 / math.tan(self.arm.fov / 2)
                cv2.drawMarker(img, (int(np.clip(W / 2 + f * c[0] / c[2], 0, W - 1)), int(np.clip(H / 2 + f * c[1] / c[2], 0, H - 1))),
                               (0, 255, 255), cv2.MARKER_CROSS, 40, 3)
            u, v = self.xy(tool[0], tool[1])
            if tele.on:                                                              # 從按下去的地方畫箭頭到現在
                z = tele.tool0
                cv2.circle(img, self.xy(z[0], z[1]), 6, (255, 255, 255), 2)
                if np.hypot(tool[0] - z[0], tool[1] - z[1]) > 0.01:
                    cv2.arrowedLine(img, self.xy(z[0], z[1]), (u, v), (0, 255, 0), 3, tipLength=0.2)
            tip = tool + look * 0.08                                                 # 藍線：夾爪往哪邊斜
            cv2.line(img, (u, v), self.xy(tip[0], tip[1]), (255, 180, 60), 4)
            cv2.circle(img, (u, v), 11, (0, 255, 255), 3)
        words = self.words(tele, None if q is None else self.arm.fk(q))
        if self.words_img[0] != words:                  # 文字有變才重畫
            bar = self.put(np.full((60, W * 2, 3), 30, np.uint8), [(*words, (12, 10), 30, (0, 255, 0) if tele.on else (180, 180, 180))])
            self.words_img = words, bar
        img[H:] = self.words_img[1]
        return img

    @staticmethod
    def words(tele, cam):
        if tele.going:
            return '先走到起始姿勢，等一下...', 'moving to start...'
        if not tele.on:
            return '手機放平、頂端朝前，一指按住 = 連上', 'phone flat, hold with 1 finger'
        zh, en = {1: ('已連上', 'LINKED'), 2: ('兩指：前後', 'PUSH/PULL')}.get(tele.fingers, ('三指：轉回朝下', 'LEVEL'))
        if cam is not None:
            tilt = math.degrees(math.acos(np.clip(-cam[1][2, 2], -1, 1)))
            zh, en = zh + f'　夾爪離朝下 {tilt:.0f}°', en + f'  tilt {tilt:.0f}'
        return (zh + '　走不到，停住', en + '  LIMIT') if tele.edge else (zh, en)

    def put(self, img, text):
        cv2 = self.cv2
        if self.pil is None:
            for _zh, en, (x, y), size, col in text:
                cv2.putText(img, en, (x, y + size), cv2.FONT_HERSHEY_SIMPLEX, size / 32, col, 2)
            return img
        Image, ImageDraw = self.pil
        im = Image.fromarray(img)
        d = ImageDraw.Draw(im)
        for zh, _en, pos, size, col in text:
            d.text(pos, zh, font=self.font[size], fill=col, stroke_width=2, stroke_fill=(0, 0, 0))
        return np.array(im)

    def show(self, *a):
        self.cv2.imshow('phone teleop', self.draw(*a))
        self.cv2.waitKey(1)


def gazebo_view_from_behind():
    """把 Gazebo 視窗的視角移到手臂正後方：這樣畫面的左右前後 = 手機的左右前後（失敗就算了，不影響遙控）"""
    import subprocess
    req = 'pose: {position: {x: -0.75, y: 0, z: 1.05}, orientation: {x: 0, y: 0.3827, z: 0, w: 0.9239}}'
    try:
        subprocess.Popen(['gz', 'service', '-s', '/gui/move_to/pose', '--reqtype', 'gz.msgs.GUICamera',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--no-window', action='store_true')
    ap.add_argument('--here', action='store_true')
    ap.add_argument('--no-touch', action='store_true')
    ap.add_argument('--arkit', action='store_true')
    ap.add_argument('--invert', action='store_true')
    ap.add_argument('--flip-y', action='store_true', help='手指往上拖、鏡頭卻往下時加這個')
    ap.add_argument('--scale', type=float, default=1.0)
    ap.add_argument('--speed', type=float, default=1.0)
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Float32MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    arm, ph = Arm(URDF), Phone(arkit=a.arkit)
    tele = Teleop(arm, a)
    rclpy.init()
    node = Node('phone_teleop')
    now = {}
    node.create_subscription(JointState, '/joint_states', lambda m: now.update(zip(m.name, m.position)), 10)
    pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
    last = {'t': time.time(), 'print': time.time(), 'n': 0}

    def tick():
        ph.poll()
        t = time.time()
        dt, last['t'] = min(t - last['t'], 0.1), t
        if not all(j in now for j in JOINTS):
            tele.msg = '等 /joint_states（Gazebo 開了嗎？）'
        else:
            q = tele.step(ph, np.array([now[j] for j in JOINTS]), dt)
            if q is not None:
                m = JointTrajectory(joint_names=JOINTS)
                pt = JointTrajectoryPoint(positions=[float(v) for v in q])
                pt.time_from_start.nanosec = 40_000_000
                m.points = [pt]
                pub.publish(m)
        if t - last['print'] > 1:
            print(f'手機 {ph.n - last["n"]:2d} 筆/秒  {tele.msg}', flush=True)
            last['print'], last['n'] = t, ph.n

    node.create_timer(1 / RATE, tick)
    if not a.no_window:
        win, view = Window(arm), {'cam': None, 'boxes': []}

        def on_cam(m):
            im = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            view['cam'] = im[:, :, ::-1] if m.encoding == 'rgb8' else im

        def on_boxes(m):
            d = list(m.data)
            view['boxes'] = [(d[i], d[i + 1]) for i in range(0, len(d) - 7, 8)]

        def show():
            q = np.array([now[j] for j in JOINTS]) if all(j in now for j in JOINTS) else None
            win.show(view['cam'], q, tele, view['boxes'])
        node.create_subscription(Image, '/wrist_camera/image', on_cam, 1)
        node.create_subscription(Float32MultiArray, '/objects_info', on_boxes, 1)      # 有開「辨識」才有方塊
        node.create_timer(1 / 12, show)
        gazebo_view_from_behind()
    print(f'等手機資料（port {PORT}）...  Ctrl+C 結束')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
