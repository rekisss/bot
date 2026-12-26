#!/usr/bin/env python3
"""手機遙控：手機怎麼動，Gazebo 的 r005 手腕鏡頭就怎麼動（12/26）

預設用 iPhone 的 HEBI Mobile I/O（免費，LeRobot 的手機遙控也是用它）：知道手機「轉多少」和「移到哪」
  安裝：/usr/bin/python3 -m pip install --user --break-system-packages --no-deps hebi-py
  app 裡 Family 設 HEBI、Name 設 mobileIO，允許相機和區域網路；不用填 IP，同一個 Wi-Fi 會自己找到
操作（手機 = 手臂的最後一節）
  手機橫拿放平、螢幕朝上、動態島在左邊，人面向手臂的前方 → 按住 B1 = 連上（第一次按會記住「前方」是哪邊）
  手機往左移 10 cm，夾爪就往左移 10 cm；手機背面朝哪，夾爪就朝哪
  放開 B1 = 停住。手機可以移回順手的地方，再按住繼續（像滑鼠拿起來重放）
  按住 B2 = 夾爪慢慢轉回朝下，並重新記住「前方」（亂掉時用，手機要放平）
  A3 滑桿 = 夾爪：往上推打開、往下拉合起來
  B5 = 精細模式 開／關：手機移 10 cm、夾爪只移 3 cm，轉動也減半（對準、下降時用）
  B8 = 鎖方向 開／關：只平移，手歪了夾爪也不會跟著歪
  B6 = 自動夾：慢慢合，碰到東西就停住夾好，手機震一下；沒夾到或掉了邊框變紅
  B7 = 打開夾爪
  走不到的地方就不動，等手機回到走得到的地方再繼續

舊的 ZIG SIM 免費版（加 --zigsim）：只有角度、沒有位置，手機平移時手臂不會動
  UDP + JSON，port 50000，打開 Quaternion 和 2D Touch
  一指按住 = 連上、滑動 = 上下左右移；兩指上下滑 = 前後；三指 = 轉回朝下

參數
  --no-window  不要開對照視窗
  --here       不要先走到起始姿勢，從現在的姿勢開始
  --no-touch   沒有觸控資料時用：收到資料就一直同步（沒有致能鍵，小心）
  --ip 192.168.1.121   自動找不到手機時，直接指定手機的 IP
  --zigsim     改用 ZIG SIM
  --invert     轉的方向整個相反時加這個
  --scale 1.5  移動倍率（預設 1 = 手機移 10 cm、夾爪移 10 cm）
  --speed 1.5  整體速度倍率（預設 1.6，太快就調小）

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
FINE = 0.3              # 精細模式的移動倍率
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
    hint = '手指按住手機螢幕 = 開始同步（按了沒反應：ZIG SIM 要打開 2D Touch）'
    grip = 0.0
    Rcal = None
    fine = lock = False
    events = ()

    def notify(self, note):
        pass

    def __init__(self, port=PORT):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('0.0.0.0', port))
        self.s.setblocking(False)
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
        q = xyz(d.get('quaternion'), 4)
        if q is None or np.linalg.norm(q) < 0.5:        # 沒有、或全 0（剛開始那筆）
            return
        self.q = q / np.linalg.norm(q)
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


def steady(d, scale):
    """🧠 防手抖：手幾乎不動時濾很重（穩），動得快時濾很輕（跟得上）。d = 差多少，scale = 多大算「動得快」"""
    return float(np.clip(0.06 + 0.3 * d / scale, 0.06, 0.35))


class Gripper:
    """自動夾：命令一直往內合，手指卻不動了 = 碰到東西了。
    🧠 這是用「位置誤差」猜有沒有碰到，量不到真正的力。之後裝了壓力感測器（FSR），
       把 touched() 換成「壓力 > 門檻」、hold 換成力控制（步驟 13）就好，其他不用改"""
    OPEN, SPEED = 0.03, 0.02                            # 打開的位置（公尺）、合起來的速度（公尺/秒）
    AHEAD, STILL, WINDOW = 0.0025, 0.0006, 0.35         # 命令超前多少、手指移動少於多少、看多久 → 算碰到
    SQUEEZE = 0.003                                     # 碰到後再往內壓一點，才夾得緊

    def __init__(self):
        self.state, self.cmd, self.hist, self.msg = 'idle', None, [], ''

    def touched(self, pos, t):
        self.hist = [h for h in self.hist if t - h[0] <= self.WINDOW + 0.1] + [(t, pos.copy())]
        old = [h for h in self.hist if t - h[0] >= self.WINDOW]
        return bool(old) and np.all(np.abs(pos - old[-1][1]) < self.STILL) and np.all(pos - self.cmd > self.AHEAD)

    def step(self, pos, slide, event, t, dt):
        """pos = 兩指現在位置。回傳 (要送的命令 或 None, 通知 'hit'/'miss'/'drop'/None)"""
        note = None
        if slide:                                       # 手動滑桿優先
            if self.state != 'manual':
                self.cmd = pos.copy()
            self.state, self.msg = 'manual', ''
            self.cmd = np.clip(self.cmd + slide * 0.04 * dt, 0, self.OPEN)
            return self.cmd, None
        if self.state == 'manual':
            self.state = 'idle'
        if event == 'grip':
            self.state, self.cmd, self.hist, self.msg = 'closing', pos.copy(), [], '夾取中...'
        elif event == 'open':
            self.state, self.cmd, self.msg = 'opening', pos.copy(), ''
        if self.state == 'closing':
            self.cmd = np.maximum(self.cmd - self.SPEED * dt, 0)
            if self.touched(pos, t):
                self.state, self.cmd, self.msg, note = 'holding', np.maximum(pos - self.SQUEEZE, 0), '夾到了', 'hit'
            elif np.all(pos < 0.001):
                self.state, self.msg, note = 'idle', '沒夾到', 'miss'
        elif self.state == 'holding':
            if np.all(pos - self.cmd < 0.0005):         # 手指追上命令了 = 中間沒東西擋著 → 掉了
                self.state, self.msg, note = 'idle', '掉了', 'drop'
        elif self.state == 'opening':
            self.cmd = np.minimum(self.cmd + 0.04 * dt, self.OPEN)
            if np.all(self.cmd >= self.OPEN):
                self.state = 'idle'
        else:
            return None, None
        return self.cmd, note


def level_frame(R):
    """手機放平時的姿態 R → 「水平」的參考座標（x 右、y 前、z 上）。
    🧠 ARKit 的世界座標有一根軸剛好對齊重力，所以手機放得有點歪也沒關係：
       找最接近螢幕朝向的那根軸當「上」，再把手機頂端的方向壓到水平面當「前」"""
    k = int(np.argmax(np.abs(R[:, 2])))
    up = np.zeros(3)
    up[k] = np.sign(R[k, 2])
    fwd = R[:, 1] - up * (R[:, 1] @ up)
    fwd /= np.linalg.norm(fwd)
    return np.column_stack([np.cross(fwd, up), fwd, up])


class HebiPhone:
    """HEBI Mobile I/O：ARKit 的位置＋角度、按鈕 B1/B2、滑桿 A3（讀法參考 LeRobot 的 teleop_phone.py）"""
    hint = '手機橫拿放平、動態島在左，按住 B1 = 連上'
    OFFSET = np.array([0.0, -0.02, 0.04])               # 鏡頭離手機中心多遠（LeRobot 用的值，iPhone 14 Pro 量的）

    def __init__(self, ip=None):
        self.ip = ip
        self.fine = self.lock = False
        self.events, self.out, self.was = [], [], set()
        try:
            import hebi
        except ImportError:
            raise SystemExit('還沒裝 hebi-py：/usr/bin/python3 -m pip install --user --break-system-packages --no-deps hebi-py')
        self.hebi = hebi
        self.t, self.n, self.q, self.pos, self.touch, self.grip = 0.0, 0, None, None, [], 0.0
        self.has_touch = True
        self.Rcal = None                                # 「前方」是哪邊（第一次按 B1、或按 B2 時記住）
        self.seen = {}                                  # 按鈕、滑桿：每個封包只帶一部分，要記住上次的值
        self.state = '找手機中：打開 HEBI Mobile I/O（Family = HEBI、Name = mobileIO、同一個 Wi-Fi）'
        self.new, self.flat = None, True
        import threading
        threading.Thread(target=self.loop, daemon=True).start()

    @staticmethod
    def my_ips():
        import subprocess
        try:
            out = subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split()
        except OSError:
            out = []
        return [i for i in out if i.startswith(('192.168.', '10.')) or i.startswith('172.') and not i.startswith('172.17.')]

    def find(self):
        """找手機。廣播常被 WSL 或路由器擋住 → 不行就把同一個網段的 IP 一個一個問"""
        mine = self.my_ips()
        nets = sorted({i.rsplit('.', 1)[0] for i in mine})
        ways = [('直接問 ' + self.ip, [self.ip], 4)] if self.ip else \
            [('廣播', [n + '.255' for n in nets], 4), ('逐一問同網段 254 個 IP', [f'{n}.{k}' for n in nets[:2] for k in range(1, 255) if f'{n}.{k}' not in mine], 8)]
        for how, addrs, secs in ways:
            if not addrs:
                continue
            print(f'找手機：{how}（電腦 IP：{" ".join(mine) or "?"}）', flush=True)
            look = self.hebi.Lookup(addrs)              # 重複呼叫會共用同一個，所以要 reset 才會換位址
            look.reset(addrs)
            look.lookup_frequency = 2.0
            end = time.time() + secs
            while time.time() < end:
                time.sleep(0.5)
                seen = [(e.family, e.name) for e in look.entrylist]
                if seen:                                # 名稱沒照設也認：優先 HEBI/mobileIO，不然拿第一個
                    pick = next((x for x in seen if x[1].lower() == 'mobileio'), seen[0])
                    print(f'看到裝置：{seen} → 用 {pick}', flush=True)
                    g = look.get_group_from_names([pick[0]], [pick[1]], 2000)
                    if g is not None:
                        return g
        self.tries = getattr(self, 'tries', 0) + 1
        if self.tries == 1:
            print("""還沒找到，檢查手機：
  1. HEBI Mobile I/O 開著、停在有 B1 按鈕的畫面，螢幕沒鎖
  2. iPhone 設定 → 隱私權與安全性 → 區域網路 → HEBI Mobile I/O 打開（改完把 app 整個關掉重開）
  3. iPhone 設定 → Wi-Fi → 點網路右邊的 (i) → 看「IP 位址」，前三段要跟上面的電腦 IP 一樣；VPN、iCloud 私密轉送先關掉
  4. 知道手機 IP 就直接指定：/usr/bin/python3 ~/bot/tools/phone_teleop.py --ip 192.168.1.XXX""", flush=True)
        return None

    def loop(self):                                     # 收資料會等待，放背景才不會卡住控制
        while True:
            group = self.find()
            if group is None:
                time.sleep(1.0)
                continue
            print('找到手機：HEBI Mobile I/O', flush=True)
            fb, miss = self.hebi.GroupFeedback(group.size), 0
            io = self.controls(group)
            while miss < 10:                            # 連續收不到 → 重新找
                f = group.get_next_feedback(reuse_fbk=fb)
                miss = miss + 1 if f is None else 0
                if f is not None:
                    self.read(f[0])
                while io is not None and self.out:
                    self.send(io, self.out.pop(0))
            print('手機斷線，重新尋找', flush=True)

    LABELS = {1: 'MOVE', 2: 'DOWN', 3: '-', 4: '-', 5: 'FINE', 6: 'GRIP', 7: 'OPEN', 8: 'LOCK'}

    def controls(self, group):
        """把手機按鍵改成看得懂的字（失敗也沒關係，只是字沒變）"""
        try:
            from hebi._internal.mobile_io import MobileIO
            io = MobileIO(group)
            for k, name in self.LABELS.items():
                io.set_button_label(k, name, blocking=True)
            return io
        except Exception as e:
            print(f'按鍵名稱沒改成（{e}），不影響使用', flush=True)
            return None

    @staticmethod
    def send(io, what):
        try:
            if what == 'buzz':
                io.send_vibrate(blocking=False)
            elif what[0] == 'led':
                io.set_led_color(what[1], blocking=False)
            else:
                io.set_button_output(what[1], what[2], blocking=False)
        except Exception as e:
            print(f'手機提示送不出去：{e}', flush=True)

    def notify(self, note):
        self.out += {'hit': ['buzz', ('led', 'green')], 'miss': [('led', 'red')], 'drop': ['buzz', ('led', 'red')],
                     'clear': [('led', 'transparent')]}.get(note, [])

    def press(self, down):
        """處理「剛按下去」的那一刻"""
        for k in down - self.was:
            if k == 5:
                self.fine = not self.fine
                self.out.append(('ring', 5, int(self.fine)))
            elif k == 8:
                self.lock = not self.lock
                self.out.append(('ring', 8, int(self.lock)))
            elif k in (6, 7):
                self.events.append('grip' if k == 6 else 'open')
                self.notify('clear')
        self.was = down

    def pin(self, name, has, get, ch):
        now = time.time()
        if has(ch):
            self.seen[name] = float(get(ch)), now
        v, t = self.seen.get(name, (0.0, 0.0))
        return v if now - t < 0.5 else 0.0              # 太久沒更新 → 當成放開（安全）

    def read(self, f):
        down = {c for c in range(1, 9) if self.pin(f'b{c}', f.io.b.has_int, f.io.b.get_int, c) > 0.5}
        self.press(down)
        b1, b2 = 1 in down, 2 in down
        a3 = self.pin('a3', f.io.a.has_float, f.io.a.get_float, 3)
        q, p = np.array(f.ar_orientation, float), np.array(f.ar_position, float)
        if not (np.isfinite(q).all() and np.isfinite(p).all() and abs(np.linalg.norm(q) - 1) < 0.1):
            self.state = '手機有連上，但還沒有位置：允許 app 用相機，拿著手機慢慢晃一下'
            return
        acc = np.array(f.accelerometer, float)          # 靜止時加速度計量到的就是重力 → 知道手機有沒有放平
        g = np.linalg.norm(acc)
        self.flat = abs(acc[2]) / g > 0.75 if np.isfinite(g) and g > 0.1 else True     # 41° 以內；沒資料就不檢查
        self.state = None
        q = np.array([q[1], q[2], q[3], q[0]]) / np.linalg.norm(q)          # HEBI 是 w x y z → x y z w
        p = p - quat_R(q) @ self.OFFSET
        # 🧠 app 是橫的（動態島在左邊）：橫拿時的「右、前」是手機本身的「-y、+x」→ 右乘「繞 z 轉 -90°」
        x, y, z, w = q
        q = np.array([x - y, x + y, z - w, z + w]) * math.sqrt(0.5)
        self.new = q, p, 3 if b2 else 1 if b1 else 0, a3

    def poll(self):
        new, self.new = self.new, None                  # 一次拿走一整筆，角度和位置才會是同一刻的
        if new is None:
            return
        self.q, self.pos, fingers, a3 = new
        self.grip = a3 if abs(a3) > 0.15 else 0.0
        self.t, self.n = time.time(), self.n + 1
        if fingers and (self.Rcal is None or fingers == 3):
            R = quat_R(self.q)
            if self.flat:
                self.Rcal = level_frame(R)
            elif self.Rcal is None:
                self.state, fingers = '第一次按 B1 要把手機放平（像放在桌上）', 0
        self.touch = [np.zeros(2)] * fingers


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
        self.mode = (False, False)                      # (精細, 鎖方向)
        self.msg = ''
        self.edge = False
        self.grip_msg = ''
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
        self.p_f = np.zeros(3)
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
            self.msg = getattr(ph, 'state', None) or ('手機沒資料' if not fresh else ph.hint)
            return self.q if was else None              # 放開的那一刻：停在現在的位置
        mode = (ph.fine, ph.lock)
        if not self.on or n != self.fingers or mode != self.mode:   # 剛按下、或換了模式 → 重新歸零，不會跳
            if not self.on:
                self.q = np.clip(q_now, self.arm.lo, self.arm.hi)
            self.on, self.fingers, self.mode = True, n, mode
            self.zero(ph)

        # ① 夾爪要朝哪
        if n >= 3:
            rv = rot_vec(self.R0.T @ self.R_down)       # 三指：轉回朝下
        elif n == 2:
            rv = np.zeros(3)                            # 兩指：方向鎖住
        else:
            # 🧠 r = q0⁻¹ ⊗ q（你 12/18 推的）換到鏡頭的軸：r_cam = C r Cᵀ，目標 g = g0 ⊗ r_cam
            r = self.Rq0.T @ quat_R(ph.q)
            rv = PHONE_TO_CAM @ rot_vec(r.T if self.a.invert else r) * (0 if ph.lock else 0.5 if ph.fine else 1)
        if np.linalg.norm(rv - self.r_f) > math.pi:     # 轉過 180° 時同一個角度有兩種寫法，直接跟上不要繞一圈
            self.r_f = rv
        self.r_f += steady(np.linalg.norm(rv - self.r_f), 0.15) * (rv - self.r_f)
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
        if ph.pos is not None and self.pos0 is not None and ph.Rcal is not None and n < 3:
            # 🧠 手機移動多少（換到水平座標：x 右、y 前、z 上）→ 手臂座標（x 前、y 左、z 上）
            d = ph.Rcal.T @ (ph.pos - self.pos0)
            d = np.array([d[1], -d[0], d[2]]) * self.a.scale * (FINE if ph.fine else 1)
            self.p_f += steady(np.linalg.norm(d - self.p_f), 0.02) * (d - self.p_f)
            w = self.w0 + self.p_f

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
            return tele.msg.split('（')[0], 'phone flat, hold B1 / 1 finger'
        zh, en = {1: ('已連上', 'LINKED'), 2: ('兩指：前後', 'PUSH/PULL')}.get(tele.fingers, ('三指：轉回朝下', 'LEVEL'))
        if cam is not None:
            tilt = math.degrees(math.acos(np.clip(-cam[1][2, 2], -1, 1)))
            zh, en = zh + f'　夾爪離朝下 {tilt:.0f}°', en + f'  tilt {tilt:.0f}'
        for flag, a, b in ((tele.mode[0], '精細', 'FINE'), (tele.mode[1], '鎖方向', 'LOCK'), (tele.grip_msg, tele.grip_msg, 'GRIP')):
            if flag:
                zh, en = zh + '　' + a, en + '  ' + b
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
    ap.add_argument('--zigsim', action='store_true')
    ap.add_argument('--ip', help='手機的 IP（自動找不到時用）')
    ap.add_argument('--invert', action='store_true')
    ap.add_argument('--flip-y', action='store_true', help='手指往上拖、鏡頭卻往下時加這個')
    ap.add_argument('--scale', type=float, default=1.0)
    ap.add_argument('--speed', type=float, default=1.6)
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Float32MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    arm, ph = Arm(URDF), Phone() if a.zigsim or a.no_touch else HebiPhone(a.ip)
    tele = Teleop(arm, a)
    rclpy.init()
    node = Node('phone_teleop')
    now = {}
    node.create_subscription(JointState, '/joint_states', lambda m: now.update(zip(m.name, m.position)), 10)
    pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
    grip_pub = node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 1)
    fingers = ['finger_left_joint', 'finger_right_joint']
    gripper = Gripper()

    def move_grip(slide, t, dt):
        if not all(f in now for f in fingers):
            return
        event = ph.events.pop(0) if ph.events else None
        cmd, note = gripper.step(np.array([now[f] for f in fingers]), slide, event, t, dt)
        tele.grip_msg = gripper.msg
        if note:
            ph.notify(note)
            print(f'夾爪：{gripper.msg}', flush=True)
        if cmd is not None:
            m = JointTrajectory(joint_names=fingers)
            m.points = [JointTrajectoryPoint(positions=[float(c) for c in cmd])]
            m.points[0].time_from_start.nanosec = 50_000_000
            grip_pub.publish(m)

    last = {'t': time.time(), 'print': time.time(), 'n': 0}

    def tick():
        ph.poll()
        t = time.time()
        dt, last['t'] = min(t - last['t'], 0.1), t
        if not all(j in now for j in JOINTS):
            tele.msg = '等 /joint_states（Gazebo 開了嗎？）'
        else:
            q = tele.step(ph, np.array([now[j] for j in JOINTS]), dt)
            move_grip(ph.grip if t - ph.t < STALE else 0.0, t, dt)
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
    print('等手機資料...  Ctrl+C 結束')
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
