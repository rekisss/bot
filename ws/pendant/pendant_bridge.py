#!/usr/bin/env python3
"""
機械手臂示教器 橋接程式 v5（跑在 WSL2 的 ROS 2 Jazzy）

  v5：自動尋找 ESP32 —— 不用再改 ESP_IP，示教器插電幾秒後自己出現畫面
      橋接程式每秒對區網廣播「D」→ ESP32 回「H,三角形數」→ 記住 IP、連 TCP、傳網格
      ESP32 重開（三角形數 = 0）→ 自動重傳網格；5 秒沒回應 → 回到廣播尋找
      ⚠️ WSL2 要用 mirrored 網路模式（.wslconfig），廣播才出得去

  ROS 2  ──UDP 5005──▶  ESP32   J 關節角度 / Q 每個 link 的位姿 / E 末端位置
                                L 關節極限 / G 目標姿態（MoveIt 規劃的終點）
                                W 規劃路徑（末端走過的點）/ S 規劃狀態 / D 尋找示教器
         ◀──UDP 同一個 port──   T,x,y,z 目標點 / X 執行 / C 取消（執行中 = 停止）
                                H,三角形數 回應尋找（我在這）
         ──TCP 5006──▶          T 每個零件的簡化三角網格（含頂點法向量，連上時傳一次）
                                I 相機影像（JPEG）

執行（start_all.launch.py 已經會自動開，通常不用手動跑）：
  source ~/ros2_ws/install/setup.bash
  python3 pendant_bridge.py

用示教器叫 MoveIt 規劃：要先開 MoveIt
  ros2 launch r005_moveit_config start_all.launch.py

測試目標姿態殘影（不用開 MoveIt）：
  ros2 topic pub --once /pendant/ghost std_msgs/msg/Float64MultiArray "{data: [1.0, 0.5, -0.5, 0.0, 0.5, 0.0]}"
"""
import os
import math
import time
import socket
import struct
import xml.etree.ElementTree as ET

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState, Image, CompressedImage
from std_msgs.msg import Float64MultiArray, Float32MultiArray
from tf2_ros import Buffer, TransformListener
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory

import glob
import json
import subprocess
from rclpy.action import ActionClient
from std_srvs.srv import Empty

try:                                                  # MoveIt（沒裝也能跑，只是不能從示教器下指令）
    from moveit_msgs.msg import (DisplayTrajectory, Constraints, PositionConstraint, JointConstraint,
                                 OrientationConstraint, BoundingVolume, MoveItErrorCodes)
    from moveit_msgs.action import MoveGroup, ExecuteTrajectory
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose, PointStamped, Quaternion
    HAS_MOVEIT = True
except ImportError:
    DisplayTrajectory = None
    HAS_MOVEIT = False

# ===================== 使用者設定（只要改這裡） =====================
ESP_IP = ""                                 # 空白 = 自動尋找（建議）；廣播被擋時才手動填小螢幕「系統」頁的 IP
UDP_PORT, TCP_PORT = 5005, 5006
FIND_PERIOD = 1.0                           # 每幾秒找一次 / 點名一次
LOST_AFTER = 5.0                            # 幾秒沒回應就當作斷線，回到廣播尋找
RESEND_GAP = 3.0                            # 兩次重傳網格至少隔幾秒（避免一直重傳）

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
BASE = 'world'
LINKS = ['base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6', 'tool0']   # TF 樹由底到頂
TOOL = 'tool0'

URDF_PATH = os.path.expanduser('~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf')
MAX_FACES = 450                             # 每個零件最多幾個三角形（太多 ESP32 會變慢）

CAM_TOPIC = '/camera/image/compressed'      # 相機影像的 topic（ESP32-CAM 送的 JPEG，12/21 改）
CAM_FPS = 6
CAM_W, CAM_H = 400, 300
JPEG_QUALITY = 60
USE_SIM_CAM = True                          # 12/26：相機頁先看 Gazebo 的手腕鏡頭（實體 ESP32-CAM 之後另外做，改 False 換回來）
SIM_CAM_TOPIC = '/wrist_camera/image'       # Gazebo 手腕鏡頭（沒壓縮的 Image）
DET_TOPIC = '/locate_object/image/compressed'   # v7 辨識頁：locate_object 畫好框的 Gazebo 相機影像（12/26）
DET_W, DET_H = 320, 240                     # 辨識頁的影像比較小，右邊留位置放座標

GHOST_TIMEOUT = 20.0                        # RViz 規劃的目標姿態最多顯示幾秒
PLAN_TIMEOUT = 120.0                        # 示教器規劃的結果最多保留幾秒（等你按執行）

PLANNING_GROUP = ''                         # MoveIt 的規劃群組；空白 = 自動從 SRDF 讀
SRDF_GLOB = '~/ros2_ws/src/r005_moveit_config/config/*.srdf'
KEEP_ORIENTATION = True                     # 移動時盡量保持末端姿態（搆不到會自動放寬再試一次）
ORIENT_TOL = 0.3                            # 姿態容許誤差（弧度）
VEL_SCALE = 0.3                             # 速度、加速度只用 30%（安全）
REPLAN_IF_MOVED = 0.05                      # 規劃之後手臂被動過超過 0.05 rad → 不執行、重新規劃

# 狀態碼（要跟 pendant.ino 一樣）
S_IDLE, S_PLANNING, S_OK, S_FAIL, S_EXEC, S_DONE, S_EXEC_FAIL, S_NO_MOVEIT = range(8)

# v7 任務頁的快捷鍵（12/22）
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
HOME_Q = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]                              # 回原點：全部 0（直立）
READY_Q = [0.0026, -0.2550, -1.4500, 0.0141, -1.4539, 0.0115]        # 夾爪朝下預備（步驟 10 加練的解；12/26 joint6 從 -179° 改 0°：
                                                                     # 兩指夾爪轉 180° 一樣，不用每次多轉半圈，也不會貼著極限）
DETOUR = 1.5                                # 規劃出來的路比「直接走」長 1.5 倍以上 → 重新規劃，挑最短的
MAX_REPLAN = 2
ABOVE = 0.06                                                         # 走到物體：停在頂面上方幾公尺
TEACH_FILE = os.path.expanduser('~/pendant/teach_points.json')       # 示教點存這裡（重開還在）
TEACH_MAX = 10
ARRIVE_TOL = math.radians(2.0)                                       # 播放：每個關節離目標 < 2° 才算到
ARRIVE_TIMEOUT = 20.0                                                # 最多等幾秒
TARGET_MAX_AGE = 3.0                                                 # /target_point 超過幾秒沒更新就不算
GHOST_REACHED = 0.02                        # 每個關節都離目標 < 0.02 rad → 算到達，殘影消失
# ====================================================================


# =====================================================================
#  幾何工具
# =====================================================================
def load_stl(path):
    """回傳 (N, 3, 3) 的三角形陣列。二進位、ASCII STL 都可以。"""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) > 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + n * 50 == len(data):                                   # 二進位 STL
            raw = np.frombuffer(data, dtype=np.uint8, offset=84, count=n * 50).reshape(n, 50)
            tri = raw[:, 12:48].copy().view('<f4').reshape(n, 3, 3)
            return tri.astype(np.float64)
    verts = [list(map(float, line.split()[1:4]))                       # ASCII STL
             for line in data.decode(errors='ignore').splitlines()
             if line.strip().startswith('vertex')]
    return np.array(verts, dtype=np.float64).reshape(-1, 3, 3)


def weld(tri, tol=1e-6):
    """STL 每個三角形的頂點是分開存的 → 把位置相同的頂點合併，變成「頂點表 + 面表」"""
    key = np.round(tri.reshape(-1, 3) / tol).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    inv = np.asarray(inv).reshape(-1)
    verts = np.zeros((len(uniq), 3))
    verts[inv] = tri.reshape(-1, 3)
    return verts, inv.reshape(-1, 3)


def cluster_decimate(verts, faces, cell):
    """格點簡化：同一個小方格裡的頂點合併成一個（取平均），被壓扁的三角形丟掉"""
    key = np.floor(verts / cell).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    inv = np.asarray(inv).reshape(-1)
    nv = len(uniq)
    sums = np.zeros((nv, 3))
    np.add.at(sums, inv, verts)
    newv = sums / np.bincount(inv, minlength=nv)[:, None]
    f = inv[faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    if len(f) == 0:
        return newv[:0], f
    _, keep = np.unique(np.sort(f, axis=1), axis=0, return_index=True)   # 重複的面只留一個
    f = f[np.sort(keep)]
    used = np.unique(f)
    remap = -np.ones(nv, dtype=int)
    remap[used] = np.arange(len(used))
    return newv[used], remap[f]


def simplify(tri, max_faces):
    """把 STL 簡化到 max_faces 個三角形以內（方格從小慢慢放大，直到夠少）"""
    verts, faces = weld(tri)
    if len(faces) <= max_faces:
        return verts, faces
    cell = np.linalg.norm(verts.max(0) - verts.min(0)) / 80
    v, f = verts, faces
    for _ in range(30):
        v, f = cluster_decimate(verts, faces, cell)
        if len(f) <= max_faces:
            break
        cell *= 1.2
    return v, f


def vertex_normals(v, f):
    """🧠 頂點法向量 = 周圍每個面的法向量加起來（外積長度 = 2 × 面積，所以大的面影響大）再正規化"""
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    vn = np.zeros_like(v)
    for k in range(3):
        np.add.at(vn, f[:, k], fn)
    length = np.linalg.norm(vn, axis=1, keepdims=True)
    length[length == 0] = 1
    return vn / length


def rpy_to_mat(r, p, y):
    """🧠 URDF 的 rpy → 旋轉矩陣 R = Rz(yaw) · Ry(pitch) · Rx(roll)"""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp,     cp * sr,                cp * cr]])


def axis_angle_mat(axis, angle):
    """🧠 Rodrigues 公式：繞任意軸 axis 轉 angle 弧度的旋轉矩陣"""
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def homog(R, t):
    """旋轉 R + 平移 t → 4×4 齊次轉換矩陣"""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def mat_to_quat(R):
    """旋轉矩陣 → 四元數 (x, y, z, w)"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def quat_to_rpy(q):
    """🧠 四元數 → roll / pitch / yaw（pitch 接近 ±90° 會有萬向鎖）"""
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def resolve(uri):
    if uri.startswith('package://'):
        pkg, rest = uri[len('package://'):].split('/', 1)
        return os.path.join(get_package_share_directory(pkg), rest)
    if uri.startswith('file://'):
        return uri[len('file://'):]
    return uri


def parse_origin(elem):
    if elem is None:
        return np.eye(3), np.zeros(3)
    xyz = np.array([float(x) for x in elem.get('xyz', '0 0 0').split()])
    R = rpy_to_mat(*[float(x) for x in elem.get('rpy', '0 0 0').split()])
    return R, xyz


def broadcast_addrs():
    """🧠 區網廣播位址：192.168.1.112 → 192.168.1.255（假設 /24 網段，家用路由器幾乎都是）
       用 UDP「假連線」到外面問作業系統：要出去的話會用哪張網卡、哪個 IP（不會真的送封包）"""
    addrs = ['255.255.255.255']
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        if not ip.startswith('127.'):
            addrs.insert(0, ip.rsplit('.', 1)[0] + '.255')
    except OSError:
        pass
    return addrs


# =====================================================================
#  URDF：正運動學 + 關節極限
# =====================================================================
class Chain:
    """⚠️ 正運動學（FK）：給每個關節角度，從 world 一節一節乘下去，算出每個 link 的位姿。
       這就是 robot_state_publisher 在做的事，口試一定會問。"""

    def __init__(self, root):
        self.joints = {}                       # child link → 關節資料
        for j in root.findall('joint'):
            R, xyz = parse_origin(j.find('origin'))
            axis_el = j.find('axis')
            lim = j.find('limit')
            self.joints[j.find('child').get('link')] = dict(
                name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                T0=homog(R, xyz),
                axis=[float(a) for a in axis_el.get('xyz').split()] if axis_el is not None else [1, 0, 0],
                lo=float(lim.get('lower', '-1e9')) if lim is not None else -1e9,
                hi=float(lim.get('upper', '1e9')) if lim is not None else 1e9)

    def fk(self, q):
        """q = {關節名稱: 角度}，回傳 {link 名稱: 4×4 矩陣（相對 world）}"""
        T = {}

        def get(link):
            if link in T:
                return T[link]
            j = self.joints.get(link)
            if j is None:                      # 樹根（world）
                T[link] = np.eye(4)
                return T[link]
            M = get(j['parent']) @ j['T0']                         # 先到關節的固定位置
            a = q.get(j['name'], 0.0)
            if j['type'] in ('revolute', 'continuous'):
                M = M @ homog(axis_angle_mat(j['axis'], a), np.zeros(3))   # 再繞關節軸轉
            elif j['type'] == 'prismatic':
                M = M @ homog(np.eye(3), np.array(j['axis']) * a)          # 或沿軸滑動
            T[link] = M
            return M

        return {l: get(l) for l in LINKS}

    def ik(self, seed, p_goal, R_goal, names, iters=40):
        """🧠 數值 IK：從 seed 出發一步一步靠近，所以會停在「離 seed 最近」的那個解。走不到回傳 None"""
        info = {j['name']: (child, j) for child, j in self.joints.items()}
        lo = np.array([info[n][1]['lo'] for n in names]) + 0.03
        hi = np.array([info[n][1]['hi'] for n in names]) - 0.03
        q = np.clip(np.array(seed, float), lo, hi)
        for _ in range(iters):
            T = self.fk(dict(zip(names, q)))
            p, R = T[TOOL][:3, 3], T[TOOL][:3, :3]
            E = R_goal @ R.T
            v = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2
            c = (np.trace(E) - 1) / 2
            ang = math.atan2(np.linalg.norm(v), c)
            if np.linalg.norm(v) > 1e-9:
                v = v / np.linalg.norm(v) * ang
            elif c < 0:
                v = np.array([0, 0, math.pi])              # 剛好差 180°：隨便挑一個方向開始轉
            dp = p_goal - p
            if np.linalg.norm(dp) < 5e-4 and ang < 2e-3:
                return q
            J = []
            for n in names:                                # Jacobian：移動 = 軸 × (末端 − 關節位置)，轉動 = 軸
                child, j = info[n]
                a = T[child][:3, :3] @ np.array(j['axis'], float)
                J.append(np.concatenate([np.cross(a, p - T[child][:3, 3]), 0.2 * a]))
            J = np.array(J).T
            e = np.concatenate([dp, 0.2 * v])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-5 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.4, 0.4), lo, hi)
        return None

    def limits_deg(self, joint_names):
        out = []
        for name in joint_names:
            j = next((j for j in self.joints.values() if j['name'] == name), None)
            if j is None or j['type'] == 'continuous' or j['hi'] - j['lo'] > 100:
                out += [-9999, 9999]                               # 沒有極限
            else:
                out += [math.degrees(j['lo']), math.degrees(j['hi'])]
        return out


def build_meshes(root, log):
    """把每個 link 的 visual mesh 簡化成低多邊形 + 頂點法向量（座標在 link 自己的座標系）。
       回傳 {link 編號: 要傳給 ESP32 的 bytes}"""
    meshes = {}
    for link in root.findall('link'):
        name = link.get('name')
        if name not in LINKS:
            continue
        all_v, all_n, all_f, offset = [], [], [], 0
        for vis in link.findall('visual'):
            mesh = vis.find('geometry/mesh')
            if mesh is None:
                continue
            try:
                tri = load_stl(resolve(mesh.get('filename')))
            except Exception as e:
                log.warn(f'{name}：讀不到 mesh（{e}）')
                continue
            scale = np.array([float(s) for s in mesh.get('scale', '1 1 1').split()])
            v, f = simplify(tri * scale, MAX_FACES)
            if len(f) == 0:
                continue
            n = vertex_normals(v, f)
            R, xyz = parse_origin(vis.find('origin'))             # 🧠 visual 的 origin：先旋轉、再平移
            v = v @ R.T + xyz
            n = n @ R.T                                            # 🧠 法向量只轉、不平移
            all_v.append(v)
            all_n.append(n)
            all_f.append(f + offset)
            offset += len(v)
        if not all_v:
            continue
        vn = np.hstack([np.vstack(all_v), np.vstack(all_n)]).astype('<f4')   # 每個頂點：x y z nx ny nz
        f = np.vstack(all_f).astype('<u2')
        if len(vn) > 4000:
            log.warn(f'{name}：頂點太多（{len(vn)}），請把 MAX_FACES 調小')
            continue
        idx = LINKS.index(name)
        meshes[idx] = bytes([idx]) + struct.pack('<HH', len(vn), len(f)) + vn.tobytes() + f.tobytes()
        log.info(f'{name}：{len(f)} 個三角形、{len(vn)} 個頂點')
    return meshes


def find_planning_group(log):
    if PLANNING_GROUP:
        return PLANNING_GROUP
    for path in glob.glob(os.path.expanduser(SRDF_GLOB)):
        try:
            g = ET.parse(path).getroot().find('group')
            if g is not None:
                log.info(f'規劃群組：{g.get("name")}（從 {os.path.basename(path)} 讀到）')
                return g.get('name')
        except Exception:
            pass
    log.warn('找不到 SRDF，規劃群組先用 "arm"；不對的話改 PLANNING_GROUP')
    return 'arm'


# =====================================================================
#  ROS 2 節點
# =====================================================================
class PendantBridge(Node):
    def __init__(self):
        super().__init__('pendant_bridge')
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)   # 允許廣播（尋找示教器）
        self.udp.bind(('0.0.0.0', 0))                      # 同一個 socket 收 ESP32 回傳的指令和回應
        self.udp.setblocking(False)
        self.tcp = None
        # 自動尋找
        self.esp_ip = ESP_IP or None                       # 目前的示教器 IP（None = 還沒找到）
        self.last_hello = 0.0                              # 上次收到 ESP32 回應的時間
        self.last_push = 0.0                               # 上次傳網格的時間
        self.searching = True
        self.pos = {}
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.cvb = CvBridge()
        self.last_img = None
        self.ghost_q = None
        self.ghost_t = 0.0
        self.ghost_timeout = GHOST_TIMEOUT
        self.path_msg = None
        # 示教器 → MoveIt
        self.plan = None                                   # 規劃好、等你按執行的軌跡
        self.planning = False
        self.pending = None                                # 最新的目標點（停手 0.4 秒才規劃）
        self.pending_t = 0.0
        self.exec_handle = None
        self.seq = 0                                       # 按「取消」之後，還在路上的舊規劃結果要作廢
        self.status_msg = f'S,{S_IDLE}'

        try:
            root = ET.parse(URDF_PATH).getroot()
            self.chain = Chain(root)
            self.meshes = build_meshes(root, self.get_logger())
        except Exception as e:
            self.get_logger().warn(f'讀不到 URDF：{URDF_PATH}（{e}）→ 只會顯示骨架')
            self.chain, self.meshes = None, {}

        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        if USE_SIM_CAM:
            self.create_subscription(Image, SIM_CAM_TOPIC, self.on_image, 1)
        else:
            self.create_subscription(CompressedImage, CAM_TOPIC, self.on_image, 1)
        self.objects, self.objects_t = [], 0.0                # locate_object 認到的所有物體（辨識頁點選用）
        self.goto_args = ()                                   # 「走過去」選的是哪一個（示教器送來的 x, y，mm）
        self.create_subscription(Float32MultiArray, '/objects_info', self.on_objects, 1)
        self.last_det = None                                  # 辨識頁的影像（畫好框的）
        self.det_page_t = 0.0                                 # 示教器上次說「我在辨識頁」的時間
        self.create_subscription(CompressedImage, DET_TOPIC, self.on_det_image, 1)
        self.create_timer(0.2, self.send_det)                 # 辨識頁的座標 5 Hz
        self.create_subscription(Float64MultiArray, '/pendant/ghost', self.on_ghost_test, 10)
        self.alts, self.best, self.replans = [], None, 0      # 備用目標、目前最短的規劃、為了縮短重規劃幾次
        self.last_goal, self.retried = None, False            # 規劃失敗時重試用
        self.target, self.target_t = None, 0.0                # locate_object 算出的物體位置（任務頁「走到物體」用）
        self.locate_proc = None                               # 「走到物體」時自動開的 locate_object
        self.goto_wait = None                                 # 等辨識結果的開始時間
        self.create_timer(0.3, self.goto_poll)
        self.aim_next = None                                  # 走到上方後要對準的方塊
        self.aim_proc, self.aim_t = None, 0.0                 # 正在對準的程式
        self.create_timer(0.2, self.aim_poll)
        self.teach = []                                       # 示教點：每一點 = 6 個關節角（rad）
        try:
            self.teach = json.load(open(TEACH_FILE))[:TEACH_MAX]
        except (OSError, ValueError):
            pass
        self.play = None                                      # 播放到第幾點（None = 沒在播放）
        self.create_timer(2.0, self.send_teach)
        if HAS_MOVEIT:
            self.create_subscription(PointStamped, '/target_point', self.on_target, 10)
        if HAS_MOVEIT:
            self.create_subscription(DisplayTrajectory, '/display_planned_path', self.on_plan, 10)
            self.group = find_planning_group(self.get_logger())
            self.move_ac = ActionClient(self, MoveGroup, '/move_action')
            self.exec_ac = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
            self.clear_oct = self.create_client(Empty, '/clear_octomap')   # 規劃失敗時清地圖重試
        else:
            self.get_logger().warn('沒有 moveit_msgs → 示教器的「移動」頁不能用')

        self.create_timer(0.02, self.poll_cmd)             # 收 ESP32 的指令和回應
        self.create_timer(FIND_PERIOD, self.find_pendant)  # 尋找 / 點名示教器
        self.create_timer(0.1, self.plan_tick)             # 停手 0.4 秒就規劃
        self.create_timer(1.0, lambda: self.tx(self.status_msg))   # 狀態每秒重送（UDP 可能掉）

        self.create_timer(0.05, self.send_joints)          # 關節 20 Hz
        self.create_timer(0.066, self.send_pose)           # 位姿 15 Hz
        self.create_timer(0.2, self.send_ghost)            # 目標姿態 5 Hz
        self.create_timer(2.0, self.send_limits)           # 關節極限，每 2 秒一次
        self.create_timer(1.0 / CAM_FPS, self.send_image)  # 影像 6 Hz
        self.create_timer(2.0, self.ensure_tcp)            # 每 2 秒檢查 TCP，斷了就重連
        self.check_timer = self.create_timer(3.0, self.check_fk)
        if self.esp_ip:
            self.get_logger().info(f'目標 ESP32：{self.esp_ip}（手動指定；UDP {UDP_PORT} / TCP {TCP_PORT}）')
        else:
            self.get_logger().info(f'自動尋找示教器中...（廣播到 {", ".join(broadcast_addrs())}）')

    # ----- 傳送工具 -----
    def tx(self, s):
        if not self.esp_ip:
            return                                         # 還沒找到示教器
        try:
            self.udp.sendto(s.encode(), (self.esp_ip, UDP_PORT))
        except OSError:
            pass

    def drop_tcp(self):
        if self.tcp:
            try:
                self.tcp.close()
            except OSError:
                pass
        self.tcp = None

    def ensure_tcp(self):
        if self.tcp or not self.esp_ip:
            return
        try:
            s = socket.create_connection((self.esp_ip, TCP_PORT), timeout=1.0)
            s.settimeout(2.0)
            self.tcp = s
            self.get_logger().info(f'TCP 連上 ESP32，傳送 {len(self.meshes)} 個零件的網格')
            for payload in self.meshes.values():
                self.tcp_send(b'T', payload)
            self.last_push = time.time()
        except OSError:
            self.tcp = None

    def tcp_send(self, kind, payload):
        if not self.tcp:
            return
        try:
            self.tcp.sendall(kind + struct.pack('<I', len(payload)) + payload)
        except OSError:
            self.get_logger().warn('TCP 斷線，2 秒後重連')
            self.drop_tcp()

    # ----- 自動尋找示教器 -----
    def find_pendant(self):
        """🧠 「發現（discovery）」：不知道對方 IP 時，對整個區網喊一聲，誰回答就是誰。
           找到之後改成點名（直接傳給它），只用來確認它還活著。"""
        now = time.time()
        if self.last_hello and now - self.last_hello > LOST_AFTER and not self.searching:
            self.get_logger().warn(f'示教器 {LOST_AFTER:.0f} 秒沒回應 → 重新尋找')
            self.searching = True
            self.drop_tcp()
        targets = [self.esp_ip] if (self.esp_ip and not self.searching) else broadcast_addrs()
        if self.esp_ip and self.searching:
            targets.append(self.esp_ip)                    # 舊的 IP 也問一下（多半還是它）
        for addr in targets:
            try:
                self.udp.sendto(b'D,1', (addr, UDP_PORT))
            except OSError:
                pass

    def on_hello(self, ip, tris):
        """ESP32 回應：H,三角形數"""
        self.last_hello = time.time()
        if self.searching:
            self.searching = False
            self.get_logger().info(f'找到示教器：{ip}')
        if ip != self.esp_ip:                              # 換了 IP（路由器重開、換網路）
            self.esp_ip = ip
            self.drop_tcp()
        if tris == 0 and self.meshes and time.time() - self.last_push > RESEND_GAP:
            self.get_logger().info('示教器沒有網格（剛開機或重開）→ 重新傳送')
            self.drop_tcp()                                # 重連 TCP 時會把網格整包重傳
            self.ensure_tcp()

    def lookup(self, frame):
        try:
            return self.tf_buf.lookup_transform(BASE, frame, Time()).transform
        except Exception:
            return None

    # ----- 關節、極限 -----
    def on_joints(self, msg):
        for name, p in zip(msg.name, msg.position):        # 依名字存，不管順序
            self.pos[name] = p

    def send_joints(self):
        if self.pos:
            self.tx('J,' + ','.join(f'{math.degrees(self.pos.get(j, 0.0)):.1f}' for j in JOINTS))

    def send_limits(self):
        if self.chain:
            self.tx('L,' + ','.join(f'{v:.1f}' for v in self.chain.limits_deg(JOINTS)))

    # ----- 位姿（3D 頁、末端頁） -----
    def send_pose(self):
        vals = []
        for f in LINKS:
            tr = self.lookup(f)
            if tr is None:
                return                                     # 還有 link 沒有 TF → 這次先不送
            t, q = tr.translation, tr.rotation
            vals += [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
        self.tx('Q,' + ','.join(f'{v:.4f}' for v in vals))

        tr = self.lookup(TOOL)
        if tr is not None:
            t = tr.translation
            r, p, y = quat_to_rpy(tr.rotation)
            self.tx(f'E,{t.x*1000:.1f},{t.y*1000:.1f},{t.z*1000:.1f},'
                    f'{math.degrees(r):.1f},{math.degrees(p):.1f},{math.degrees(y):.1f}')

    def check_fk(self):
        """自我驗證：自己算的 FK 和 TF 比一比，誤差應該 < 1 mm"""
        if not self.chain or not self.pos:
            return
        fk = self.chain.fk(self.pos)
        err = []
        for f in LINKS:
            tr = self.lookup(f)
            if tr is None:
                return
            t = tr.translation
            err.append(np.linalg.norm(fk[f][:3, 3] - [t.x, t.y, t.z]) * 1000)
        self.get_logger().info(f'FK 自我驗證：和 TF 的最大誤差 {max(err):.2f} mm'
                               + ('（正確 ✅）' if max(err) < 1 else '（不對，檢查 URDF ⚠️）'))
        self.check_timer.cancel()

    # ----- 目標姿態殘影 -----
    def on_plan(self, msg):
        """MoveIt 規劃完成 → 取軌跡的最後一個點當目標"""
        if not msg.trajectory:
            return
        jt = msg.trajectory[-1].joint_trajectory
        if jt.points:
            self.ghost_q = dict(zip(jt.joint_names, jt.points[-1].positions))
            self.ghost_t = time.time()
            self.ghost_timeout = GHOST_TIMEOUT

    def on_ghost_test(self, msg):
        """測試用：直接給 6 個關節角度（弧度）"""
        self.ghost_q = dict(zip(JOINTS, msg.data))
        self.ghost_t = time.time()
        self.ghost_timeout = GHOST_TIMEOUT

    def send_ghost(self):
        if self.ghost_q is None or not self.chain:
            return
        reached = self.pos and all(abs(self.pos.get(j, 0) - a) < GHOST_REACHED for j, a in self.ghost_q.items())
        if reached or time.time() - self.ghost_t > self.ghost_timeout:
            self.clear_ghost()
            return
        q = dict(self.pos)
        q.update(self.ghost_q)
        fk = self.chain.fk(q)
        vals = []
        for f in LINKS:
            M = fk[f]
            vals += list(M[:3, 3]) + list(mat_to_quat(M[:3, :3]))
        self.tx('G,' + ','.join(f'{v:.4f}' for v in vals))
        if self.path_msg:
            self.tx(self.path_msg)

    def clear_ghost(self):
        self.ghost_q = None
        self.path_msg = None
        self.tx('G,0')                                     # 叫 ESP32 把殘影、路徑清掉
        self.tx('W,0')

    # =================================================================
    #  示教器 → MoveIt：規劃、執行、停止
    # =================================================================
    def set_status(self, state, val=0.0, relaxed=False):
        self.status_msg = f'S,{state},{val:.2f},{1 if relaxed else 0}'
        self.tx(self.status_msg)

    def poll_cmd(self):
        while True:
            try:
                data, addr = self.udp.recvfrom(256)
            except (BlockingIOError, OSError):
                return
            cmd = data.decode(errors='ignore').strip().split(',')
            if cmd[0] == 'H':                              # 示教器回應尋找
                try:
                    self.on_hello(addr[0], int(float(cmd[1])) if len(cmd) > 1 else 0)
                except ValueError:
                    pass
                continue
            if cmd[0] == 'A' and len(cmd) >= 2:            # v7：示教器現在在哪一頁（辨識頁才送畫框影像）
                if cmd[1] == 'detect':
                    if not self.on_detect():
                        self.get_logger().info('示教器切到辨識頁')
                    self.det_page_t = time.time()
                    self.ensure_locate()                   # 辨識頁要有人在算
                else:
                    self.det_page_t = 0.0
                continue
            if not HAS_MOVEIT:
                self.set_status(S_NO_MOVEIT)
                continue
            if cmd[0] == 'T' and len(cmd) == 4:            # 新的目標點
                self.pending = [float(c) for c in cmd[1:]]
                self.pending_t = time.time()
                self.set_status(S_PLANNING)
            elif cmd[0] == 'X':
                self.execute()
            elif cmd[0] == 'C':
                self.cancel()
            elif cmd[0] == 'K' and len(cmd) >= 2:          # v7 任務頁的快捷鍵；辨識頁：K,goto,x,y（選的那個，mm）
                self.task(cmd[1], cmd[2:])
            elif cmd[0] == 'R' and len(cmd) >= 2:          # v7 示教頁
                self.teach_cmd(cmd[1])

    def plan_tick(self):
        if self.pending and not self.planning and time.time() - self.pending_t > 0.4:
            xyz, self.pending = self.pending, None
            self.start_plan(xyz, KEEP_ORIENTATION)

    def make_goal(self, xyz, keep):
        """⚠️ 一個 MoveIt 規劃請求 = 「末端要到哪裡」的限制條件（constraints）"""
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = self.group
        r.num_planning_attempts = 5
        r.allowed_planning_time = 2.0
        r.max_velocity_scaling_factor = VEL_SCALE
        r.max_acceleration_scaling_factor = VEL_SCALE
        r.start_state.is_diff = True                       # 從目前的姿勢出發
        r.workspace_parameters.header.frame_id = BASE
        r.workspace_parameters.min_corner.x = r.workspace_parameters.min_corner.y = r.workspace_parameters.min_corner.z = -2.0
        r.workspace_parameters.max_corner.x = r.workspace_parameters.max_corner.y = r.workspace_parameters.max_corner.z = 2.0

        c = Constraints()
        pc = PositionConstraint()                          # 位置：tool0 要在目標點 5 mm 的小球裡
        pc.header.frame_id = BASE
        pc.link_name = TOOL
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.w = 1.0
        pc.constraint_region = BoundingVolume(primitives=[sphere], primitive_poses=[pose])
        pc.weight = 1.0
        c.position_constraints.append(pc)

        tr = self.lookup(TOOL)
        if keep and tr is not None:                        # 姿態：跟現在一樣（容許 ORIENT_TOL）
            oc = OrientationConstraint()
            oc.header.frame_id = BASE
            oc.link_name = TOOL
            oc.orientation = tr.rotation
            oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = ORIENT_TOL
            oc.weight = 1.0
            c.orientation_constraints.append(oc)
        r.goal_constraints.append(c)
        g.planning_options.plan_only = True                # ⚠️ 只規劃，不動！
        return g

    def start_plan(self, xyz, keep):
        self.aim_next = None                               # 移動頁自己選的目標：不用對準
        if not self.move_ac.server_is_ready():
            self.get_logger().warn('連不到 move_group：先開 start_all.launch.py')
            self.set_status(S_NO_MOVEIT)
            return
        self.planning = True
        t0, seq = time.time(), self.seq
        self.move_ac.send_goal_async(self.make_goal(xyz, keep)).add_done_callback(
            lambda f: self.on_plan_accepted(f, xyz, keep, t0, seq))

    def on_plan_accepted(self, fut, xyz, keep, t0, seq):
        gh = fut.result()
        if not gh.accepted:
            self.planning = False
            self.set_status(S_FAIL, -1)
            return
        gh.get_result_async().add_done_callback(lambda f: self.on_plan_result(f, xyz, keep, t0, seq))

    def on_plan_result(self, fut, xyz, keep, t0, seq):
        res = fut.result().result
        ok = res.error_code.val == MoveItErrorCodes.SUCCESS
        self.planning = False
        if self.pending or seq != self.seq:                # 規劃途中你又動了目標、或按了取消 → 這個結果作廢
            return
        if not ok and keep:                                # 保持姿態搆不到 → 放寬姿態再試一次
            self.start_plan(xyz, False)
            return
        if xyz is None and ok:                             # 路太繞 → 再規劃，留最短的
            plan = res.planned_trajectory
            length, direct = self.path_len(plan)
            if self.best is None or length < self.best[0]:
                self.best = (length, plan)
            if length > DETOUR * direct + 0.2 and self.replans < MAX_REPLAN:
                self.replans += 1
                self.get_logger().info(f'路有點繞（{length / max(direct, 1e-3):.1f} 倍）→ 重新規劃第 {self.replans} 次')
                self.send_plan(self.last_goal, retry=self.retried, alts=self.alts, again=True)
                return
        if xyz is None and self.best is not None:          # 用留下來最短的（重規劃失敗也有得用）
            ok = True
            res.planned_trajectory = self.best[1]
        if not ok and xyz is None and self.alts:           # 最近的姿勢撞到東西 → 換下一個近的
            self.get_logger().info(f'這個姿勢不行（{res.error_code.val}）→ 換下一個')
            self.send_plan(self.alts[0], alts=self.alts[1:])
            return
        if not ok and xyz is None and not self.retried and self.last_goal is not None:
            # 常見：手臂剛停在物體旁邊，OctoMap 把手臂（或移動中留下的殘影）當成障礙物 → 起點就「撞到」
            # → 清掉 OctoMap，等相機重建 1.5 秒（重建時會扣掉手臂），同一個目標再試一次
            self.get_logger().warn(f'規劃失敗（{res.error_code.val}）→ 清 OctoMap 再試一次')
            if self.clear_oct.service_is_ready():
                self.clear_oct.call_async(Empty.Request())
            self.planning = True
            g = self.last_goal
            t = self.create_timer(1.5, lambda: (t.cancel(), self.send_plan(g, retry=True)))
            return
        if not ok:
            self.plan = None
            self.clear_ghost()
            self.stop_play()
            self.set_status(S_FAIL, res.error_code.val)
            self.get_logger().info(f'規劃失敗，error code {res.error_code.val}')
            return

        self.plan = res.planned_trajectory
        jt = self.plan.joint_trajectory
        self.ghost_q = dict(zip(jt.joint_names, jt.points[-1].positions))
        self.ghost_t = time.time()
        self.ghost_timeout = PLAN_TIMEOUT
        pts = []                                           # 路徑：取最多 30 個點，用 FK 算出末端位置
        for i in np.linspace(0, len(jt.points) - 1, min(30, len(jt.points))).astype(int):
            q = dict(self.pos)
            q.update(zip(jt.joint_names, jt.points[i].positions))
            pts += list(self.chain.fk(q)[TOOL][:3, 3])
        self.path_msg = 'W,' + ','.join(f'{v:.4f}' for v in pts)
        dt = time.time() - t0
        self.set_status(S_OK, dt, relaxed=not keep)
        self.get_logger().info(f'規劃成功（{dt:.2f} s，{len(jt.points)} 個點）' + ('，姿態有放寬' if not keep else ''))
        if self.play is not None:                          # 示教播放中：不用等按執行
            self.execute()

    def execute(self):
        if self.plan is None or self.exec_handle is not None or self.aim_proc is not None:
            return
        jt = self.plan.joint_trajectory
        start = dict(zip(jt.joint_names, jt.points[0].positions))
        if any(abs(self.pos.get(j, 0) - a) > REPLAN_IF_MOVED for j, a in start.items()):
            self.get_logger().warn('規劃之後手臂動過了 → 不執行，請重新規劃')
            self.plan = None
            self.clear_ghost()
            self.set_status(S_FAIL, -100)
            return
        if not self.exec_ac.server_is_ready():
            self.set_status(S_NO_MOVEIT)
            return
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = self.plan
        self.plan = None                                   # 一份規劃只能執行一次
        self.set_status(S_EXEC)
        self.get_logger().info('執行中...')
        self.exec_ac.send_goal_async(goal).add_done_callback(self.on_exec_accepted)

    def on_exec_accepted(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.set_status(S_EXEC_FAIL, -1)
            return
        self.exec_handle = gh
        gh.get_result_async().add_done_callback(self.on_exec_result)

    def start_aim(self, o):
        """12/27：走到方塊上方之後，張開夾爪、用手腕鏡頭對準 → 停在「準備夾」的位置（不往下夾）
        做法跟自動夾放同一套：~/bot/tools/pick_place.py --aim"""
        path = os.path.expanduser('~/bot/tools/pick_place.py')
        if not os.path.exists(path):
            self.get_logger().warn('找不到 ~/bot/tools/pick_place.py → 只走到上方，沒有對準')
            return False
        x, y, z = o['xyz']
        log = open(os.path.expanduser('~/.ros/aim_from_pendant.log'), 'w')
        self.aim_proc = subprocess.Popen(
            ['/usr/bin/python3', path, '--no-window', f'--aim={x:.4f},{y:.4f},{z:.4f},{o["yaw"]:.4f}'],
            stdout=log, stderr=subprocess.STDOUT)
        self.aim_t = time.time()
        self.get_logger().info('到上方了 → 張開夾爪、手腕鏡頭對準（log：~/.ros/aim_from_pendant.log）')
        return True

    def aim_poll(self):
        if self.aim_proc is None:
            return
        code = self.aim_proc.poll()
        if code is None:
            if time.time() - self.aim_t > 40:              # Gazebo 很慢時也夠；再久就是卡住了
                self.stop_aim()
                self.set_status(S_EXEC_FAIL, -300)
            return
        self.aim_proc = None
        self.set_status(S_DONE if code == 0 else S_EXEC_FAIL, 0 if code == 0 else -300)
        self.get_logger().info('對準了，可以夾了' if code == 0 else f'沒有對準（{code}），看 ~/.ros/aim_from_pendant.log')

    def stop_aim(self):
        if self.aim_proc is not None:
            self.aim_proc.terminate()
            self.aim_proc = None

    def on_exec_result(self, fut):
        val = fut.result().result.error_code.val
        self.exec_handle = None
        o, self.aim_next = self.aim_next, None
        if val == MoveItErrorCodes.SUCCESS and o is not None and self.start_aim(o):
            return                                         # 還沒完：對準完才顯示「完成」
        self.set_status(S_DONE if val == MoveItErrorCodes.SUCCESS else S_EXEC_FAIL, val)
        self.get_logger().info('執行完成' if val == MoveItErrorCodes.SUCCESS else f'執行失敗（{val}）')
        if self.play is not None:
            if val == MoveItErrorCodes.SUCCESS:
                # 「執行完成」不代表手臂真的到了：Gazebo 比真實時間慢、手臂跟不上命令。
                # → 一直看 /joint_states，6 個關節都離這一點 < ARRIVE_TOL 才算到；最多等 ARRIVE_TIMEOUT 秒
                self.wait_arrive(self.teach[self.play])
            else:
                self.get_logger().warn(f'播放停在第 {self.play + 1} 點（執行失敗 {val}）')
                self.stop_play()

    def cancel(self):
        """取消規劃；執行中的話 = 停止（軟體停止，不能取代實機的硬體急停！）"""
        self.pending = None
        self.plan = None
        self.goto_wait = None
        self.aim_next = None
        self.stop_aim()
        self.stop_play()
        self.seq += 1
        if self.exec_handle is not None:
            self.exec_handle.cancel_goal_async()
            self.get_logger().warn('停止！')
        self.clear_ghost()
        self.set_status(S_IDLE)


    # =================================================================
    #  v7 任務頁：回原點 / 夾爪朝下預備 / 走到物體（一樣「先規劃、看殘影、按執行才動」）
    # =================================================================
    def on_objects(self, msg):
        d = list(msg.data)
        self.objects = [dict(xyz=tuple(d[i:i + 3]), yaw=d[i + 3], box=tuple(int(v) for v in d[i + 4:i + 8]))
                        for i in range(0, len(d) - 7, 8)]
        self.objects_t = time.time()

    def pick_object(self, args):
        """示教器選的那個（送來 x, y mm）→ 找最新辨識結果裡最近的；沒指定就拿第一個"""
        if not self.objects or time.time() - self.objects_t > TARGET_MAX_AGE:
            return None
        if len(args) >= 2:
            try:
                x, y = float(args[0]) / 1000, float(args[1]) / 1000
            except ValueError:
                return None
            o = min(self.objects, key=lambda o: math.hypot(o['xyz'][0] - x, o['xyz'][1] - y))
            return o if math.hypot(o['xyz'][0] - x, o['xyz'][1] - y) < 0.04 else None
        return self.objects[0]

    def tool_yaw(self):
        """tool0 現在的 x 軸在桌面上朝哪（弧度）"""
        tr = self.lookup(TOOL)
        if tr is None:
            return 0.0
        q = tr.rotation
        r00 = 1 - 2 * (q.y * q.y + q.z * q.z)
        r10 = 2 * (q.x * q.y + q.z * q.w)
        return math.atan2(r10, r00)

    def on_target(self, msg):
        self.target = (msg.point.x, msg.point.y, msg.point.z)
        self.target_t = time.time()

    def ensure_locate(self):
        if self.locate_proc is not None and self.locate_proc.poll() is None:
            return                                         # 已經在跑
        log = open(os.path.expanduser('~/.ros/locate_from_pendant.log'), 'w')
        self.locate_proc = subprocess.Popen(
            ['ros2', 'run', 'r005_apps', 'locate_object', '--ros-args', '-p', 'use_sim_time:=true'],
            stdout=log, stderr=subprocess.STDOUT)
        self.get_logger().info('自動開 locate_object（log：~/.ros/locate_from_pendant.log）')

    def goto_poll(self):
        if self.goto_wait is None:
            return
        if self.objects and time.time() - self.objects_t < 1.0:
            self.goto_wait = None
            self.task('goto', self.goto_args)              # 有新鮮的位置了 → 規劃
        elif time.time() - self.goto_wait > 8.0:
            self.goto_wait = None
            self.get_logger().warn('8 秒內沒辨識到物體：相機看得到嗎？（方塊在手臂前方？沒被手臂擋住？）')
            self.set_status(S_FAIL, -200)

    def joint_goal(self, q):
        g = self.make_goal((0, 0, 0), False)
        c = Constraints()
        for name, val in zip(ARM_JOINTS, q):
            jc = JointConstraint(joint_name=name, position=float(val),
                                 tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
            c.joint_constraints.append(jc)
        g.request.goal_constraints = [c]
        return g

    def nearest_down(self, xyz, box_yaw):
        """夾爪朝下夾這個方塊的所有關節解，離現在的姿勢最近的排前面。
        🧠 同一個位置有很多種手臂姿勢：手指對方塊有 4 個方向（正方形）× 手腕可以翻面。
           以前只給 MoveIt「末端要到哪」，它隨機挑一種 → 有時候挑到很遠的，就繞一大圈"""
        if self.chain is None or not all(j in self.pos for j in ARM_JOINTS):
            return []
        now = np.array([self.pos[j] for j in ARM_JOINTS])
        x, y, _z = xyz
        base = np.array(READY_Q)
        base[0] = math.atan2(y, x)                         # 底座轉向方塊的標準姿勢
        flip = base.copy()
        flip[3] += math.pi if flip[3] < 0 else -math.pi    # 手腕翻面：joint4 轉 180°、joint5 反號
        flip[4] = -flip[4]
        sols = []
        for k in range(4):
            th = box_yaw + k * math.pi / 2
            c, s_ = math.cos(th), math.sin(th)
            R = np.array([[c, s_, 0], [s_, -c, 0], [0, 0, -1.0]])        # Rz(θ) · Rx(π)
            for seed in (now, base, flip):
                q = self.chain.ik(seed, np.array(xyz, float), R, ARM_JOINTS)
                if q is not None and not any(np.max(np.abs(q - o)) < 0.05 for o in sols):
                    sols.append(q)
        # 花的時間主要看轉最多的那個關節，其他關節也算一點
        return sorted(sols, key=lambda q: np.max(np.abs(q - now)) + 0.2 * np.sum(np.abs(q - now)))

    def down_goal(self, xyz, box_yaw=None):
        g = self.make_goal(xyz, False)                     # 位置限制
        oc = OrientationConstraint()                       # 姿態：夾爪朝下
        oc.header.frame_id = BASE
        oc.link_name = TOOL
        # 🧠 12/26：以前固定 (x=1, w=0) = 夾爪朝下、而且永遠朝同一個方向 → 每次都要轉手腕（joint6）
        #    現在：夾爪繞垂直軸轉 θ 的四元數 = Rz(θ) ⊗ Rx(π) = (cos θ/2, sin θ/2, 0, 0)
        #    θ 要讓手指對準方塊的面：θ ≡ 方塊 yaw（每 90° 一樣）→ 挑離現在最近的那個 → 手腕轉最少
        th = self.tool_yaw()
        if box_yaw is not None:
            k = round((th - box_yaw) / (math.pi / 2))
            th = box_yaw + k * math.pi / 2
        oc.orientation = Quaternion(x=math.cos(th / 2), y=math.sin(th / 2), z=0.0, w=0.0)
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.1
        oc.weight = 1.0
        g.request.goal_constraints[0].orientation_constraints.append(oc)
        return g

    def task(self, name, args=()):
        if self.exec_handle is not None or self.planning or self.aim_proc is not None:
            return
        self.aim_next = None
        if not self.move_ac.server_is_ready():
            self.set_status(S_NO_MOVEIT)
            return
        if name == 'home':
            g = self.joint_goal(HOME_Q)
        elif name == 'ready':
            g = self.joint_goal(READY_Q)
        elif name == 'goto':
            self.goto_args = tuple(args)
            o = self.pick_object(args)
            if o is None and len(args) >= 2:
                self.get_logger().warn('選的那個物體現在看不到了（被擋住或移走），請重新點選')
                self.set_status(S_FAIL, -200)
                return
            if o is None:
                self.ensure_locate()                       # 辨識沒開 → 自動開，等它算出位置再規劃
                self.goto_wait = time.time()
                self.set_status(S_PLANNING)
                self.get_logger().info('走到物體：先辨識（最多等 8 秒）...')
                return
            x, y, z = o['xyz']
            above = (x, y, z + ABOVE)
            sols = self.nearest_down(above, o['yaw'])
            # 先試最近的 3 個解；都撞到東西，才退回舊做法（讓 MoveIt 自己找）
            goals = [self.joint_goal(q) for q in sols[:3]] + [self.down_goal(above, o['yaw'])]
            if sols:
                turn = np.degrees(np.max(np.abs(sols[0] - np.array([self.pos[j] for j in ARM_JOINTS]))))
                self.get_logger().info(f'找到 {len(sols)} 種手臂姿勢，選最近的（最多轉 {turn:.0f}° 的關節）')
            self.get_logger().info(f'走到物體：({x:.3f}, {y:.3f}, {z:.3f}) 上方 {ABOVE * 100:.0f} cm，'
                                   f'方塊轉 {math.degrees(o["yaw"]):.0f}°')
            self.aim_next = o                              # 執行完接著對準
            self.send_plan(goals[0], alts=goals[1:])
            return
        else:
            return
        self.send_plan(g)

    @staticmethod
    def path_len(traj):
        """(走的路有多長, 直接走有多長)：每一步取轉最多的關節，單位 rad"""
        q = np.array([p.positions for p in traj.joint_trajectory.points])
        if len(q) < 2:
            return 0.0, 0.0
        return float(np.abs(np.diff(q, axis=0)).max(axis=1).sum()), float(np.abs(q[-1] - q[0]).max())

    def send_plan(self, g, retry=False, alts=(), again=False):
        self.last_goal, self.retried, self.alts = g, retry, list(alts)
        if not again:                                      # 新的目標：之前留的最短路徑不算了
            self.best, self.replans = None, 0
        self.pending, self.plan = None, None
        self.seq += 1
        self.planning = True
        self.set_status(S_PLANNING)
        t0, seq = time.time(), self.seq
        self.move_ac.send_goal_async(g).add_done_callback(
            lambda f: self.on_plan_accepted(f, None, False, t0, seq))

    # =================================================================
    #  v7 示教頁：記錄（存現在的關節角）→ 播放（依序 規劃 → 自動執行）
    # =================================================================
    def save_teach(self):
        try:
            json.dump(self.teach, open(TEACH_FILE, 'w'))
        except OSError as e:
            self.get_logger().warn(f'示教點存不了：{e}')
        self.send_teach()

    def send_teach(self):
        pts = []
        for q in self.teach:                               # 每點用 FK 算出 tool0 位置，示教器畫在 3D 上
            if self.chain is None:
                pts += [0.0, 0.0, 0.0]
                continue
            d = dict(self.pos)
            d.update(zip(ARM_JOINTS, q))
            pts += list(self.chain.fk(d)[TOOL][:3, 3])
        self.tx('P,' + ','.join([str(len(self.teach))] + [f'{v:.4f}' for v in pts]))

    def teach_cmd(self, op):
        if op == 'add':
            if not all(j in self.pos for j in ARM_JOINTS):
                self.get_logger().warn('還沒收到 /joint_states，不能記錄')
                return
            if len(self.teach) >= TEACH_MAX:
                self.get_logger().warn(f'最多 {TEACH_MAX} 點')
                return
            self.teach.append([round(self.pos[j], 4) for j in ARM_JOINTS])
            self.get_logger().info(f'記錄第 {len(self.teach)} 點：{self.teach[-1]}')
            self.save_teach()
        elif op == 'del' and self.teach:
            self.teach.pop()
            self.save_teach()
        elif op == 'clear':
            self.teach = []
            self.save_teach()
        elif op == 'play' and self.teach and self.play is None and self.exec_handle is None:
            if not self.move_ac.server_is_ready():
                self.set_status(S_NO_MOVEIT)
                return
            self.play = 0
            self.play_next()

    def play_next(self):
        if self.play is None:
            return
        if self.play >= len(self.teach):
            self.get_logger().info('播放完成')
            self.play = None
            self.tx('V,0,0')
            self.set_status(S_DONE)
            return
        self.aim_next = None
        self.tx(f'V,{self.play + 1},{len(self.teach)}')
        self.get_logger().info(f'播放第 {self.play + 1}/{len(self.teach)} 點')
        self.send_plan(self.joint_goal(self.teach[self.play]))

    def wait_arrive(self, q):
        t0 = time.time()
        self.get_logger().info(f'等手臂真的走到第 {self.play + 1} 點...')

        def check():
            if self.play is None:                          # 中途按了停止
                timer.cancel()
                return
            err = max(abs(self.pos.get(j, 0.0) - v) for j, v in zip(ARM_JOINTS, q))
            if err < ARRIVE_TOL or time.time() - t0 > ARRIVE_TIMEOUT:
                timer.cancel()
                if err >= ARRIVE_TOL:
                    self.get_logger().warn(f'等了 {ARRIVE_TIMEOUT:.0f} 秒還差 {math.degrees(err):.1f}°，先走下一點')
                else:
                    self.get_logger().info(f'到了（{time.time() - t0:.1f} 秒，誤差 {math.degrees(err):.1f}°）')
                self.play += 1
                self.play_next()
        timer = self.create_timer(0.2, check)

    def stop_play(self):
        if self.play is not None:
            self.play = None
            self.tx('V,0,0')

    # ----- 相機 -----
    def on_image(self, msg):
        self.last_img = msg                                # 只留最新的一張

    def on_det_image(self, msg):
        self.last_det = msg

    def on_detect(self):
        return time.time() - self.det_page_t < 3.0          # 示教器每秒回報一次，3 秒沒說就當作離開了

    def send_det(self):
        if not self.on_detect():
            return
        objs = self.objects if time.time() - self.objects_t < 1.0 else []
        vals = []                                           # O,n,每個 7 個：x y z（mm）u v w h（像素）
        for o in objs[:8]:
            vals += [f'{v * 1000:.0f}' for v in o['xyz']] + [str(v) for v in o['box']]
        self.tx('O,' + ','.join([str(len(objs[:8]))] + vals))
        # 沒看到時告訴示教器為什麼：1 = 辨識程式沒有送資料（還沒開好或當掉）、2 = 有在看，但畫面上沒有紅色
        self.tx('N,' + ('0' if objs else '2' if time.time() - self.objects_t < 1.0 else '1'))

    def send_image(self):
        if not self.tcp:
            return
        if self.on_detect():                                # 辨識頁：送畫好框的 Gazebo 影像
            msg, W, H = self.last_det, DET_W, DET_H
            self.last_det = None
        else:                                               # 其他頁：送 ESP32-CAM 的影像
            msg, W, H = self.last_img, CAM_W, CAM_H
            self.last_img = None
        if msg is None:
            return
        if isinstance(msg, Image):                         # Gazebo 手腕鏡頭：沒壓縮
            img = self.cvb.imgmsg_to_cv2(msg, 'bgr8')
        else:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        h, w = img.shape[:2]
        # 12/26：放大或縮小到「剛好填滿」W×H，比例不同就把多出來的切掉（以前只縮不放 → 右邊、下面有黑框）
        k = max(W / w, H / h)
        nw, nh = max(W, round(w * k)), max(H, round(h * k))
        img = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_LINEAR)
        x0, y0 = (nw - W) // 2, (nh - H) // 2
        img = img[y0:y0 + H, x0:x0 + W]
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            self.tcp_send(b'I', jpg.tobytes())


def main():
    rclpy.init()
    node = PendantBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.drop_tcp()
        node.stop_aim()
        if node.locate_proc is not None and node.locate_proc.poll() is None:
            node.locate_proc.terminate()                   # 自動開的辨識一起關
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
