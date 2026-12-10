# 機械手臂專題｜ROS 2 從零開始學習手冊

最後更新：2026-11-30

## 目前進度

- ✅ 環境：WSL2 Ubuntu 24.04（帳號 rekis）+ ROS 2 Jazzy + Gazebo Harmonic + MoveIt（2026-09-30）
- ✅ MOGI Week 1-2：node、topic、launch、參數、service
- ✅ MOGI Week 3-4：URDF、RViz、TF、Gazebo、gz_bridge
- ✅ MOGI Week 5-6：相機、影像壓縮、IMU、EKF、RGBD 點雲、OpenCV 追紅球（2026-10-13）
- 🟡 MOGI Week 9-10：手臂組裝、ros2_control、夾取、接觸感測器完成（2026-10-13）；**下次從 Session 4 逆運動學開始**，接著 MoveIt 2（Week 7-8 導航跳過）

MOGI 練習都在 `~/ros2_ws`；專題自己的程式之後放 `~/arm_ws`。

## 專題架構總覽

會動的部分交給現成工具（深度鏡頭 + MoveIt），只有「摸」的部分自己訓練。整條流程先在 Gazebo 模擬器跑通，再換實機。

| 環節 | 做什麼 | 要不要訓練 |
| --- | --- | --- |
| 1. 深度鏡頭掃描空間 | 點雲 → OctoMap 障礙地圖 | 不用訓練 |
| 2. 物體辨識 | YOLO 找出目標，算出 3D 座標 | 微調即可 |
| 3. MoveIt 軌跡規劃 | 自動避障、算路徑（演算法） | 不用訓練 |
| 4. 夾爪執行 | 走到目標並夾取 | 不用訓練 |
| **5. 壓力感測 + 力控** | **校正 → PID 控夾力 → 實機收資料訓練** | **重點訓練** |

第 5 步會回饋到第 4 步調整夾力。模擬器能把 1–4 做到幾乎完整；第 5 步只能先寫好控制邏輯，真正的感測器訓練要在實機上做。

## 學習架構

分 8 個階段，大約 12–16 週。每個階段都有「過關條件」，達成再往下走；只看懂不算過關，要自己跑出來。

| 階段 | 學什麼 | 對應 MOGI | 過關條件 | 狀態 |
| --- | --- | --- | --- | --- |
| 0. Python 基礎 | 函式、class、list/dict、f-string、import | — | 看得懂 talker.py 每一行 | ✅ |
| 1. ROS 2 核心 | node、topic、publisher/subscriber、ros2 指令 | Week 1-2 | talker + listener 互傳訊息 | ✅ |
| 2. ROS 2 進階 | service、parameter、launch 檔 | Week 1-2 | 一個 launch 檔同時開兩個 node | ✅ |
| 3. 機器人描述與模擬 | URDF/xacro、TF、RViz、Gazebo、gz_bridge | Week 3-4 → 9-10 | 簡單手臂在 Gazebo 動起來 | ✅ |
| 4. MoveIt 軌跡規劃 | MoveIt Setup Assistant、moveit_py | Week 9-10、11-12 | 用 Python 下指令讓手臂到指定座標 | ⬜ |
| 5. 深度相機與避障 | RGBD 插件、點雲、OctoMap | Week 5-6 → MoveIt Perception | 放一個箱子擋路，手臂自己繞過 | 🟡 點雲已會接，OctoMap 待做 |
| 6. 物體辨識 | OpenCV、YOLO、cv_bridge、像素轉 3D 座標 | Week 5-6 第 7 章 | 辨識物體 → MoveIt 走過去夾起來 | ⬜ |
| 7. 力感測與控制 | Gazebo contact sensor、PID、加雜訊測試 | Week 9-10 階段三 | 夾力穩定在設定值，加雜訊也不抖 | ⬜ |

做完第 7 階段再處理自己的 Inventor 模型轉 URDF，以及採購實機；實機階段要加做 hand-eye 校正和感測器校正。

### MOGI 各週該做哪些章節

| 週次 | 必做 | 可跳過 |
| --- | --- | --- |
| Week 3-4 | world、URDF、RViz、TF Tree、spawn、gz_bridge、3D 模型（STL → DAE） | skid steer、麥克納姆輪 |
| Week 5-6 | 相機、image transport、IMU + EKF、RGBD、OpenCV | 廣角相機（有 bug）、GPS；光達快速體驗即可 |
| Week 7-8 | — | 整週跳過（移動機器人導航） |

### 每週怎麼學

- **看教材 30%，動手 70%**：每段範例自己打一遍，不要複製貼上
- **改一個地方看會怎樣**：改頻率、改 topic 名稱、故意弄壞，比看懂更有用
- **每個階段留一個產出**：用 Git 版控，之後可以當推甄作品集（例如 RGBD 點雲掃出房間的截圖）
- **卡住超過 30 分鐘就問**：把錯誤訊息和程式一起貼出來

## 核心觀念速查

### 指令貼哪裡

| 開頭長這樣 | 貼到 |
| --- | --- |
| `ros2` `cd` `colcon` `sudo` `gz` `ls` `cat` | 終端機 |
| `<link` `<joint` `<gazebo` `<sensor` | `.urdf` / `.gazebo` 檔 |
| `xxx = Node(` `launchDescriptionObject` `import` `def` | `.py` 檔 |

教材裡 `david@david-ubuntu24:~$` 或 `rekis@...$` 是提示字元，不要一起複製。

### RViz vs Gazebo

| 工具 | 顯示什麼 |
| --- | --- |
| Gazebo | 真實世界（物理模擬，有重力、碰撞） |
| RViz | 機器人「以為」的世界（只靠感測器算出來） |

車子卡牆時 Gazebo 停住、RViz 繼續跑，就是因為內部感測器（輪子、IMU）分不出「等速前進」和「卡住」。

### 加任何感測器的三步驟

1. `.urdf`：感測器**裝在哪**（link + fixed joint）→ 換實機時保留
2. `.gazebo`：**模擬**感測器的規格（解析度、更新率、雜訊）→ 換實機時改成真驅動
3. launch 檔的 `parameter_bridge`：加一行 topic，ROS 才收得到

相機另外注意 `camera_link_optical`：ROS 慣例 X 前 / Y 左 / Z 上，影像慣例 X 右 / Y 下 / Z 前。點雲方向歪掉時，把 RGBD 的 `optical_frame_id` 改成 `camera_link`。

### TF 只能有一個老大

同一段轉換（例如 `odom → base_footprint`）只能有一個 node 發布。加 EKF 時要把 bridge 的 `/tf` 那行註解掉，改由 EKF 負責。查誰在發：`ros2 topic info /tf --verbose`。

### IMU 重點

- 加速度計 + 陀螺儀（+ 磁力計），量「怎麼動、怎麼轉」，不知道「在哪裡」
- 靜止時 z 軸讀到約 9.8 m/s²（地面撐住它）
- 弱點：量不到等速運動、積分會漂移、有雜訊和偏差 → 一定要跟其他感測器融合（EKF）

## 除錯套路

### 感測器 topic 沒出現

```bash
gz topic -l | grep camera        # 問 Gazebo 有沒有在發
ros2 topic list | grep camera    # 問 ROS 有沒有收到
```

| Gazebo 有？ | ROS 有？ | 問題在 |
| --- | --- | --- |
| ❌ | ❌ | `.urdf` 或 `.gazebo` |
| ✅ | ❌ | launch 檔的 bridge，或改完沒重開 launch |

### 其他常用檢查

```bash
ros2 node list                                        # 模擬有沒有在跑
xacro <路徑>/mogi_bot.urdf > /dev/null && echo "URDF OK"   # 改完 URDF 先檢查
tail -3 <路徑>/spawn_robot.launch.py                   # launch 檔有沒有貼完整
cat -n <檔案> | sed -n '100,120p'                      # 印出指定行數，含行號
ros2 topic bw /camera/image                            # 看頻寬
ros2 topic hz /odom                                    # 看頻率
ros2 param set /ros_gz_image camera.image.compressed.jpeg_quality 20   # 執行中改參數
code <路徑>/新檔案.py                                    # 用 VS Code 開新檔案
```

### 在模擬裡直接生成物體（例如紅球）

```bash
ros2 run ros_gz_sim create -name red_ball -x 2.5 -y 0.0 -z 0.3 -string '<sdf version="1.9"><model name="red_ball"><link name="link"><inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial><collision name="c"><geometry><sphere><radius>0.1</radius></sphere></geometry></collision><visual name="v"><geometry><sphere><radius>0.1</radius></sphere></geometry><material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><emissive>0.6 0 0 1</emissive></material></visual></link></model></sdf>'
```

每顆的 `-name` 不能重複；之後要在手臂前面放待夾取的物體也可以用這招。

### 讀錯誤訊息

| 錯誤 | 意思 | 解法 |
| --- | --- | --- |
| `IndentationError: unexpected indent` | Python 縮排不對 | 每個 `xxx = Node(` 都對齊 4 格；用 Tab / Shift+Tab 整段調 |
| `'(' was never closed` | 括號沒關 | 通常是貼不完整或少貼一段；VS Code 點括號看有沒有配對 |
| `XML parsing error: not well-formed` | XML 壞了 | 常見是註解裡又有註解（`<!-- -->` 不能套娃） |
| `XML parsing error: mismatched tag` | 開關標籤對不上 | 刪東西時多刪或少刪了 `</gazebo>` 之類 |
| `Package 'xxx' not found` | 沒 clone 進 `src/` 或沒 build | `ls ~/ros2_ws/src` 確認，再 `colcon build` + source |
| `Node not found` | 那個 node 沒在跑 | 先 `ros2 node list` |

## 常見坑清單

程式跑不起來時，先照這張表由上往下檢查。

| 症狀 | 通常原因 | 解法 |
| --- | --- | --- |
| `ros2: command not found` | 新終端機沒 source，或開到 Ubuntu 26.04 視窗 | 開「Ubuntu 24.04 LTS」；`source /opt/ros/jazzy/setup.bash` 寫進 `~/.bashrc` |
| `Package 'xxx' not found` | 沒 source 工作區或沒 build | `colcon build --symlink-install` + `source install/setup.bash` |
| `No executable found` | setup.py 沒註冊或打錯字 | 檢查 `entry_points`，重新 build |
| 改了 URDF / launch 但沒變 | 沒重開 launch | `--symlink-install` 只省掉 build，**不能省掉重開** |
| 新增檔案沒生效 | 沒重新 build | 新檔案、改 `setup.py` 都要 `colcon build` 一次 |
| 改了東西完全沒反應、電腦很卡 | 舊的 Gazebo 沒關乾淨，在背景空轉（新模型被生到舊世界） | `ps aux \| grep "gz sim"` 查，有就 `pkill -9 -f "gz sim"` |
| `Could not contact service /controller_manager/...` | URDF 少了 `<ros2_control>` 區塊、`.gazebo` 沒 include，或殭屍 Gazebo | `grep -n "ros2_control"` 和 `grep -n "include"` 檢查，再清殭屍 |
| `qt_gui_main() found no plugin matching` | rqt 新外掛還沒被掃描到 | 指令後面加 `--force-discover` |
| 車子抽搐亂跑 | 兩個 node 同時發 `/cmd_vel`（例如 teleop + chase_the_ball） | 一次只開一個控制程式 |
| 在終端機打檔案路徑出現 `No such file or directory` | 路徑不是指令 | 前面接 `code` / `cat` / `ls` |
| launch 找不到 `mogi_trajectory_server` | Week 3-4 最後一節沒裝 | `git clone https://github.com/MOGI-ROS/mogi_trajectory_server` 到 `src/` |
| Gazebo 模型庫東西沒出現 | launch 檔寫死作者路徑 | `world.launch.py` 的 `/home/david/gazebo_models` 改成 `/home/rekis/gazebo_models` |
| 相機 topic 只在 Gazebo 有 | bridge 沒加那行 | launch 檔 `arguments=[...]` 補上 |
| RViz 看不到壓縮影像 | 找不到 camera_info | 加 `topic_tools` 的 relay node |
| 加 EKF 後 TF 亂跳 | 兩個 node 同時發 TF | bridge 的 `/tf` 註解掉 |
| RViz 只有 2-3 fps | 點雲 Decay Time 太大 | Decay Time 改回 0；RGBD `update_rate` 降到 10、`visualize` 設 false |
| Gazebo / RViz 黑畫面 | WSL2 顯示問題 | 確認 `echo $GALLIUM_DRIVER` 是 `d3d12`；或加 `--render-engine ogre` |
| 手臂在 Gazebo 亂抖或倒塌 | URDF 慣量或控制器參數不對 | 先用教材的手臂，流程對了再換自己的 |

### 問問題時要附上

- 完整錯誤訊息（不要只截最後一行）
- 你跑的指令
- 相關的程式檔；長檔案用 `cat` 印出來整份貼

## 附錄：從零建第一個 ROS 2 套件

目標：建一個自己的套件，跑出每秒發送一次訊息的 node。全部指令都在 Ubuntu 終端機裡執行。

### 1. 建工作區與套件

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/arm_ws/src
cd ~/arm_ws/src
ros2 pkg create --build-type ament_python my_arm --dependencies rclpy std_msgs
```

### 2. 用 VS Code 開啟

Windows 上的 VS Code 先裝 **WSL** 擴充套件，再在 Ubuntu 終端機輸入 `cd ~/arm_ws && code .`。建議開 **File → Auto Save**。

### 3. 寫 talker.py

在 `src/my_arm/my_arm/` 裡新增 `talker.py`：

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class Talker(Node):
    def __init__(self):
        super().__init__('talker')                               # node 名字
        self.pub = self.create_publisher(String, 'chatter', 10)  # 發送到 chatter
        self.create_timer(1.0, self.send)                        # 每 1 秒呼叫 send()
        self.count = 0

    def send(self):
        msg = String()
        msg.data = f'hello {self.count}'
        self.pub.publish(msg)
        self.get_logger().info(msg.data)                         # 印在終端機
        self.count += 1

def main():
    rclpy.init()
    rclpy.spin(Talker())
    rclpy.shutdown()
```

### 4. 註冊程式（最常忘記的一步）

`src/my_arm/setup.py` 的 `entry_points`：

```python
entry_points={
    'console_scripts': [
        'talker = my_arm.talker:main',
        'listener = my_arm.listener:main',
    ],
},
```

### 5. 寫 listener.py

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class Listener(Node):
    def __init__(self):
        super().__init__('listener')
        self.create_subscription(String, 'chatter', self.callback, 10)

    def callback(self, msg):
        self.get_logger().info(f'收到：{msg.data}')

def main():
    rclpy.init()
    rclpy.spin(Listener())
    rclpy.shutdown()
```

### 6. 編譯與執行

```bash
cd ~/arm_ws
colcon build --symlink-install
source install/setup.bash
ros2 run my_arm talker      # 終端機 1
ros2 run my_arm listener    # 終端機 2
```

看到 listener 印出「收到：hello N」，就懂 node 之間怎麼溝通了。

## 學習資源連結

主線用 **ROS 2 官方教學 + MOGI-ROS + MoveIt 官方文件**，其他當補充。版本一律選 **Jazzy / Gazebo Harmonic**。

| 階段 | 資源 | 用途 |
| --- | --- | --- |
| 0 | [Python 官方教學（繁中）](https://docs.python.org/zh-tw/3/tutorial/) | 讀到第 9 章 class 即可 |
| 1–2 | [ROS 2 Jazzy 官方 Tutorials 總覽](https://docs.ros.org/en/jazzy/Tutorials.html) | 做 Beginner: CLI tools 和 Client libraries |
| 1–2 | [MOGI-ROS Week 1–2：ROS 2 入門](https://github.com/MOGI-ROS/Week-1-2-Introduction-to-ROS2) | 匈牙利大學課程，Jazzy 版 |
| 3 | [MOGI-ROS Week 3–4：URDF + Gazebo](https://github.com/MOGI-ROS/Week-3-4-Gazebo-basics) | 機器人模型與模擬基礎 |
| 3, 5, 6 | [MOGI-ROS Week 5–6：Gazebo 感測器](https://github.com/MOGI-ROS/Week-5-6-Gazebo-sensors) | 相機、IMU、深度相機、OpenCV |
| 3–4 | [MOGI-ROS Week 9–10：Simple arm](https://github.com/MOGI-ROS/Week-9-10-Simple-arm) | 簡單手臂 + Gazebo + MoveIt 2 |
| 4, 6 | [MOGI-ROS Week 11–12：Robot arms](https://github.com/MOGI-ROS/Week-11-12-Robot-arms) | OpenMANIPULATOR-X、UR3e，含夾爪與手臂相機 |
| — | [mogi_trajectory_server](https://github.com/MOGI-ROS/mogi_trajectory_server) | 畫軌跡工具，Week 3 之後的 launch 都會用到 |
| 3 | [Gazebo Harmonic 文件](https://gazebosim.org/docs/harmonic/getstarted/) | 查 Sensors、ROS 2 integration |
| 3 | [ros_gz_bridge 說明](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge) | 查各種訊息怎麼橋接 |
| 3–4 | [ros2_control 官方文件（Jazzy）](https://control.ros.org/jazzy/index.html) | 控制器、硬體介面、`list_controllers` 這些指令的來源 |
| 3–4 | [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control) | r005 URDF 裡 `GazeboSimSystem` 外掛的原始碼與範例 |
| 4 | [MoveIt 2 官方文件](https://moveit.picknik.ai/main/index.html) | 從 Getting Started 開始 |
| 4 | [MoveIt Python API（moveit_py）](https://moveit.picknik.ai/main/doc/examples/motion_planning_python_api/motion_planning_python_api_tutorial.html) | 用 Python 下目標、加障礙物 |
| 5 | [MoveIt Perception Pipeline（OctoMap）](https://moveit.picknik.ai/main/doc/examples/perception_pipeline/perception_pipeline_tutorial.html) | 點雲變成避障地圖 |
| 6 | [Ultralytics YOLO + ROS Quickstart](https://docs.ultralytics.com/guides/ros-quickstart) | 含 ROS 2 node 範例、深度與點雲用法 |
| 實機 | [MoveIt Hand-Eye Calibration](https://moveit.picknik.ai/main/doc/examples/hand_eye_calibration/hand_eye_calibration_tutorial.html) | 鏡頭座標對齊手臂座標 |
| 補充 | [Articulated Robotics（YouTube 搜尋）](https://www.youtube.com/results?search_query=Articulated+Robotics+ROS2) | Josh Newans 的英文影片，講 URDF、TF、Gazebo 很清楚 |

註：MoveIt 文件是 Rolling 版，少數細節與 Jazzy 不同；照做出錯時，先確認套件名稱是否為 `ros-jazzy-*`。
