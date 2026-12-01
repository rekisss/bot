# 13｜夾力控制（模擬）：讀夾力 → PID 穩住 → 加雜訊測試

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 12 物體辨識](12-object-detection.md) · [14 觸覺夾爪實機 →](14-tactile-learning.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：一直量夾爪現在用多大力，跟目標比，用 PID 調整，讓夾力穩住；再加雜訊測試會不會抖。
> - **為什麼要做**：這是專題的重點「觸覺」，先在模擬裡把控制邏輯寫好，實機再換成真的感測器。
> - **看不懂先複習**：[12.3 PID 調水溫](../basics.md#ch12)、[7 effort](../basics.md#ch7)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件**：設定一個目標夾力，夾住方塊後力量穩在目標 ±10% 內；加上雜訊後夾爪不會一直抖。

**對應專題架構第 5 環**：壓力感測 + 力控（專題重點）。這步只在模擬裡寫好**控制邏輯**，真正的感測器校正和訓練在 14 的實機做。

**用哪支手臂**：先用**教材手臂**（[05](05-sim-arm.md)、[08](08-pick-and-place.md)），它已經有夾爪、pick_place 也會動。r005 加夾爪後再搬過去。

**模擬 ↔ 實機對照**（這步就是在練 14 要用的東西）：

| 模擬 | 實機 |
| --- | --- |
| 手指關節的 effort（馬達出力） | SO-101 伺服的負載回授 |
| effort + 人工雜訊 | FSR 壓力感測器（有雜訊、會漂） |
| 位置控制的手指 | 位置控制的伺服馬達 |

> 標 ⚠️ 的地方先查再改。這步的 PID 參數**一定要自己調**，調的過程就是學習重點。

---

## 步驟 1：讓手指回報出力

```bash
ros2 control list_hardware_interfaces        # 開著教材手臂時查
```

⚠️ 找兩根手指的關節名（下面先叫 `left_finger_joint`、`right_finger_joint`），看有沒有 `.../effort` 的 state interface。

沒有的話，教材手臂 URDF 的 `<ros2_control>` 區塊裡，兩根手指各加一行：

```xml
<state_interface name="effort"/>
```

`rb`，重開 `armstart`。

```bash
ros2 topic echo /joint_states --field effort
```

✅ 手指空夾時 effort 接近 0；夾到方塊時明顯變大。

## 步驟 2：量「閉合目標 → 夾力」的關係

先不寫控制，只觀察。`armstart` 開著，手動送不同閉合目標，記下 effort：

```bash
ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [left_finger_joint, right_finger_joint], points: [{positions: [0.01, 0.01], time_from_start: {sec: 1}}]}"
```

方塊放在兩指中間（用 08 的 pick_place 夾到一半停住最方便），閉合目標試 0.03、0.02、0.01、0.0、−0.01，各記一次 effort。

✅ 畫出來會是「越往裡夾、力越大」。這張表就是 14 校正 FSR 時要做的同一件事。

## 步驟 3：PI 控制節點 `grip_force.py`

放在 `bme_ros2_simple_arm_py` 套件裡（和 pick_place 同一個資料夾），`setup.py` 註冊 `grip_force`。

```python
#!/usr/bin/env python3
"""讀手指出力，調整閉合位置，讓夾力穩在 target。"""
import os
import random
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

FINGERS = ['left_finger_joint', 'right_finger_joint']   # ⚠️ 換成步驟 1 查到的
DT = 0.02                                               # 50 Hz


class GripForce(Node):
    def __init__(self):
        super().__init__('grip_force')
        self.target = self.declare_parameter('target', 5.0).value   # 目標夾力
        self.noise = self.declare_parameter('noise', 0.0).value     # 雜訊標準差
        self.alpha = self.declare_parameter('alpha', 1.0).value     # 低通濾波，1 = 不濾
        self.kp = self.declare_parameter('kp', 0.0005).value
        self.ki = self.declare_parameter('ki', 0.002).value

        self.pos = 0.03          # 目前送出的閉合位置（m），從張開一點開始
        self.force = 0.0         # 濾波後的力
        self.prev_err = 0.0
        self.t0 = time.time()
        self.log = open(os.path.expanduser('~/grip_log.csv'), 'w')
        self.log.write('t,force,cmd\n')

        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.pub = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.create_timer(DT, self.step)

    def on_js(self, msg):
        if not all(j in msg.name for j in FINGERS) or not msg.effort:
            return
        raw = sum(abs(msg.effort[msg.name.index(j)]) for j in FINGERS) / len(FINGERS)
        raw += random.gauss(0.0, self.noise)                      # 模擬感測器雜訊
        self.force = self.alpha * raw + (1 - self.alpha) * self.force

    def step(self):
        err = self.target - self.force                            # 力不夠 → err > 0
        # 速度型 PI：每次只算「位置要再動多少」
        delta = self.kp * (err - self.prev_err) + self.ki * err * DT
        self.prev_err = err
        self.pos = min(0.04, max(-0.01, self.pos - delta))       # 往裡夾 = 位置變小

        msg = JointTrajectory()
        msg.joint_names = FINGERS
        msg.points = [JointTrajectoryPoint(
            positions=[self.pos, self.pos],
            time_from_start=Duration(sec=0, nanosec=int(DT * 2e9)))]
        self.pub.publish(msg)
        self.log.write(f'{time.time() - self.t0:.3f},{self.force:.3f},{self.pos:.5f}\n')


def main():
    rclpy.init()
    node = GripForce()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.log.close()
    rclpy.shutdown()
```

## 步驟 4：沒雜訊，先調到穩

```bash
armstart                                                       # 終端機 1
# 用 pick_place 夾到方塊、停在空中（或手動把方塊放到兩指之間）
ros2 run bme_ros2_simple_arm_py grip_force --ros-args -p target:=5.0 -p use_sim_time:=true   # 終端機 2
```

畫圖：

```bash
python3 - <<'EOF'
import csv, matplotlib.pyplot as plt
r = list(csv.DictReader(open('/home/rekis/grip_log.csv')))
t = [float(x['t']) for x in r]
plt.subplot(2,1,1); plt.plot(t, [float(x['force']) for x in r]); plt.ylabel('force')
plt.subplot(2,1,2); plt.plot(t, [float(x['cmd']) for x in r]); plt.ylabel('cmd (m)'); plt.xlabel('t (s)')
plt.savefig('/home/rekis/grip.png'); print('存到 ~/grip.png')
EOF
explorer.exe ~
```

調參順序：

| 看到 | 改 |
| --- | --- |
| 力爬得很慢 | `ki` 加倍 |
| 力衝過頭又回來、來回晃 | `ki` 減半 |
| 晃得很快、很碎 | `kp` 減半 |

`target` 先選步驟 2 表裡中間那個值（太大夾爪做不到、太小量不準）。

✅ 力在 2–3 秒內進到 target ±10%，之後平的。📸 `13-1_無雜訊夾力曲線.png`

## 步驟 5：加雜訊、加濾波（過關）

```bash
# 加雜訊，不濾波
ros2 run bme_ros2_simple_arm_py grip_force --ros-args -p target:=5.0 -p noise:=1.0 -p use_sim_time:=true
# 加雜訊 + 低通濾波
ros2 run bme_ros2_simple_arm_py grip_force --ros-args -p target:=5.0 -p noise:=1.0 -p alpha:=0.2 -p use_sim_time:=true
```

每跑一次就畫一次圖、改檔名存起來。

✅ **過關**：有濾波的那組，`cmd` 曲線比沒濾波的平很多，力仍在 ±10% 內。📸 `13-2_雜訊對照.png`（三張並排：無雜訊 / 有雜訊 / 有雜訊+濾波）

**想一想**（寫進 notes）：`alpha` 越小越平，但反應越慢，夾易碎物時哪個比較重要？

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| effort 一直是 0 | ⚠️ 這版 gz_ros2_control 的位置控制可能不回報出力 | 改用 Gazebo 的 force_torque 感測器裝在手指關節上，bridge `gz.msgs.Wrench` → `geometry_msgs/msg/Wrench`，`on_js` 改成讀它 |
| （做的時候遇到就補上） | | |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 12 物體辨識](12-object-detection.md) · [14 觸覺夾爪實機 →](14-tactile-learning.md) · [指令網站](https://rekisss.github.io/bot/)
