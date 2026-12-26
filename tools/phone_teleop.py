#!/usr/bin/env python3
"""手機遙控：手機怎麼動，Gazebo 的 r005 手腕鏡頭就怎麼動（12/26）

手機（ZIG SIM，UDP + JSON，port 50000）：打開 Quaternion 和 2D Touch，頻率 30 或 60
電腦：Gazebo + MoveIt 開著 → python3 phone_teleop.py

操作：手機平拿，頂端朝前，像拿電視遙控器（12/26 晚改版：先前轉手機只會原地轉，很難移到想去的地方）
  一指按住 = 移動：手機往左右轉 → 夾爪往左右；手機頂端抬高 → 往前、壓低 → 往後（像雷射筆指桌面）
             同時手指上下滑 → 夾爪升高、降低。夾爪方向保持不變
  兩指按住 = 轉鏡頭：手機怎麼轉，鏡頭就在原地怎麼轉
  放開     = 停住。手機可以轉回順手的姿勢，再按住繼續（每次按下都會重新歸零）

參數
  --here       不要先走到起始姿勢，從現在的姿勢開始
  --no-touch   沒有觸控資料時用：收到資料就一直同步（沒有致能鍵，小心）
  --arkit      ZIG SIM PRO：用 ARKit 的位置，手機真的移動多少、鏡頭就移動多少（還沒實測）
  --invert     轉的方向整個相反時加這個
  --scale 1.5  移動放大倍率（預設 1 = 手機轉 30° 移動約 26 cm）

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
MAX_VEL = 1.8           # 每個關節最快幾 rad/s（約 100°/s；Gazebo 只跑一半速度，再快它也跟不上）
STALE = 0.4             # 幾秒沒收到手機資料就當斷線
GAIN = 0.5              # 一指移動：手機轉 1 rad（57°）移動幾公尺
PAN = 0.15              # 手指上下滑半個螢幕 = 升降幾公尺
DEADZONE = 0.06         # 手指小抖動不算拖曳
FLOOR = 0.03            # 夾取點、手腕離地至少幾公尺
SMOOTH = 0.7            # 低通濾波：1 = 不濾，越小越穩但越慢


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
        by_child = {j.find('child').get('link'): j for j in ET.parse(urdf).getroot().findall('joint')}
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

    def zero(self, ph):
        """歸零（按下的那一刻）：記住手機 q0、鏡頭姿態 g0"""
        self.p0, self.R0, _ = self.arm.fk(self.q)
        self.Rq0, self.pos0 = quat_R(ph.q), ph.pos
        self.t0 = [t.copy() for t in ph.touch]
        self.r_f, self.d_f = np.zeros(3), np.zeros(3)
        self.d_ok = np.zeros(3)                         # 最後一個走得到的位移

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

        rv, d = np.zeros(3), np.zeros(3)                # rv：鏡頭轉多少（相機座標）；d：移動多少（world）
        if ph.pos is not None and self.pos0 is not None or n >= 2:
            # 🧠 r = q0⁻¹ ⊗ q（你 12/18 推的），換到相機的軸：r_cam = C r Cᵀ，目標 g = g0 ⊗ r_cam
            r = self.Rq0.T @ quat_R(ph.q)
            rv = PHONE_TO_CAM @ rot_vec(r.T if self.a.invert else r)
        if ph.pos is not None and self.pos0 is not None:
            d = self.R0 @ PHONE_TO_CAM @ self.Rq0.T @ (ph.pos - self.pos0) * self.a.scale
        elif n == 1:
            # 🧠 雷射筆：看手機頂端（y 軸）指的方向，左右 = 方位角、上下 = 仰角，跟歸零時比差多少
            y0, y1 = self.Rq0[:, 1], quat_R(ph.q)[:, 1]
            yaw = math.atan2(y0[0] * y1[1] - y0[1] * y1[0], y0[0] * y1[0] + y0[1] * y1[1])
            pitch = math.asin(np.clip(y1[2], -1, 1)) - math.asin(np.clip(y0[2], -1, 1))
            sign = -1 if self.a.invert else 1
            d = np.array([pitch, sign * yaw, 0]) * GAIN * self.a.scale     # 手臂前方 = +x、左邊 = +y
            if ph.touch and self.t0:
                m = ph.touch[0][1] - self.t0[0][1]
                m = 0.0 if abs(m) < DEADZONE else m - math.copysign(DEADZONE, m)
                d[2] = (-m if self.a.flip_y else m) * PAN
        if np.linalg.norm(rv - self.r_f) > math.pi:     # 轉過 180° 時同一個角度有兩種寫法，直接跟上不要繞一圈
            self.r_f = rv
        self.r_f += SMOOTH * (rv - self.r_f)
        self.d_f += SMOOTH * (d - self.d_f)

        Rg = self.R0 @ rot_exp(self.r_f)
        # 走得到就走；走不到（超出範圍）→ 只保留走得到的方向，沿著邊界滑，不會整個卡住
        edge = True
        for mask in ([1, 1, 1], [0, 1, 1], [1, 0, 1], [1, 1, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1], [0, 0, 0]):
            want_d = np.where(mask, self.d_f, self.d_ok)
            goal = self.arm.solve(self.q, self.p0 + want_d, Rg)
            p, R, _ = self.arm.fk(goal)
            if np.linalg.norm(p - self.p0 - want_d) < 0.008 and np.linalg.norm(rot_vec(Rg @ R.T)) < 0.1 \
                    and self.arm.lowest(goal) >= FLOOR:
                self.d_ok, edge = want_d, not all(mask)
                break
        dq = goal - self.q
        big = np.max(np.abs(dq))
        dq *= min(1.0, MAX_VEL * dt / big) if big > 1e-9 else 1.0     # 限速：最快的關節剛好 MAX_VEL
        new = self.q + dq
        low = self.arm.lowest(new)
        lag = math.degrees(np.max(np.abs(self.q - q_now)))             # Gazebo 裡的手臂落後命令幾度
        self.msg = ('移動中' if n == 1 else '轉鏡頭中') + ('（到邊界了）' if edge else '') + f'  手臂落後 {lag:.0f}°'
        if low < FLOOR and low < self.arm.lowest(self.q):
            self.msg = '太靠近地面，停住（往上移）'
            return self.q
        self.q = new
        return new


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--here', action='store_true')
    ap.add_argument('--no-touch', action='store_true')
    ap.add_argument('--arkit', action='store_true')
    ap.add_argument('--invert', action='store_true')
    ap.add_argument('--flip-y', action='store_true', help='手指往上拖、鏡頭卻往下時加這個')
    ap.add_argument('--scale', type=float, default=1.0)
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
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
