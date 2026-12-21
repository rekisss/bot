# 11｜深度相機避障：點雲 → OctoMap → MoveIt 自己繞

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 10 r005 接 MoveIt](10-r005-moveit.md) · [12 物體辨識 →](12-object-detection.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：在手臂旁架一顆深度相機，把它看到的點變成「哪裡被佔住」的方塊地圖，MoveIt 就會自己繞開。
> - **為什麼要做**：07 是我「告訴」MoveIt 哪裡有箱子；這步改成相機「看到」就避開，才是真的會看。
> - **看不懂先複習**：[12.1 OctoMap](../basics.md#ch12)、[6 深度相機](../basics.md#ch6)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件**：在 Gazebo 放一個箱子擋路，**沒有用程式加障礙物**，手臂規劃時自己繞過去。

> ✅ **過關（2026-12-21 晚上）**：手臂伸到正前方、目標 joint1 轉 90°，中間 45° 放一根 40 cm 柱子 → 規劃出的軌跡自己繞過去。實際做法跟下面原本的步驟有 4 個不同，**以「12/21 實際做法」這一節為準**。

**對應專題架構第 1 環**：深度鏡頭掃描空間 → 障礙地圖（不用訓練）。

**前置**：[10](10-r005-moveit.md) 過關（r005 + MoveIt 可以規劃）；[04](04-sensors.md) 做過 RGBD 點雲。

官方參考：[MoveIt Perception Pipeline](https://moveit.picknik.ai/main/doc/examples/perception_pipeline/perception_pipeline_tutorial.html)

> 標 ⚠️ 的地方先查再改，以查到的為準。

---

## 觀念：三個東西的關係

| 東西 | 是什麼 | 誰產生 |
| --- | --- | --- |
| 點雲 PointCloud2 | 幾萬個 (x, y, z) 點 | 深度相機 |
| OctoMap | 把空間切成小方塊，有點的方塊 = 被佔住 | MoveIt 的 occupancy map monitor |
| Planning Scene | MoveIt 規劃時避開的所有東西 | move_group（包含 OctoMap） |

在 07 是用 Python **手動**加障礙物；這步改成相機**看到**什麼就避開什麼。

## 步驟 1：在 r005 旁邊架一顆固定的深度相機

和 04「加感測器三步驟」一樣。相機固定在底座斜上方，往下看工作區。

`r005_arm.urdf` 的 `</robot>` 上面加：

```xml
<!-- 1. 裝在哪：底座前上方，往下斜 0.6 rad -->
<joint name="camera_joint" type="fixed">
  <parent link="base_link"/>
  <child link="camera_link"/>
  <origin xyz="0.6 0 0.8" rpy="0 0.6 3.1416"/>
</joint>
<link name="camera_link">
  <visual><geometry><box size="0.03 0.1 0.03"/></geometry></visual>
</link>

<!-- 影像座標用的 optical frame（X 右、Y 下、Z 前） -->
<joint name="camera_optical_joint" type="fixed">
  <parent link="camera_link"/>
  <child link="camera_link_optical"/>
  <origin xyz="0 0 0" rpy="-1.5708 0 -1.5708"/>
</joint>
<link name="camera_link_optical"/>

<!-- 2. 模擬規格 -->
<gazebo reference="camera_link">
  <sensor name="rgbd_camera" type="rgbd_camera">
    <camera>
      <horizontal_fov>1.25</horizontal_fov>
      <image><width>320</width><height>240</height></image>
      <clip><near>0.1</near><far>3.0</far></clip>
      <optical_frame_id>camera_link_optical</optical_frame_id>
    </camera>
    <always_on>1</always_on>
    <update_rate>10</update_rate>
    <visualize>false</visualize>
    <topic>camera</topic>
  </sensor>
</gazebo>
```

⚠️ `base_link` 換成 10 步驟 1 查到的底座名字。`xyz` 是相機位置，先用這組，RViz 看了再調。

## 步驟 2：bridge 加點雲

`one_arm.launch.py` 的 `parameter_bridge` 那行 `arguments` 改成：

```python
arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
           '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
           '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
           '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
           '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image']
```

```bash
cd ~/ros2_ws && rb
pkill -9 -f "gz sim"
ros2 launch r005_arm one_arm.launch.py
gz topic -l | grep camera          # Gazebo 有沒有在發
ros2 topic hz /camera/points       # ROS 有沒有收到，約 10 Hz
```

用 04 的除錯表：Gazebo 有、ROS 沒有 → bridge；兩邊都沒有 → URDF 或 world 少了 Sensors 外掛（見卡關紀錄）。

## 步驟 3：RViz 確認點雲方向

RViz：Fixed Frame `world`（或 `base_link`）→ Add → PointCloud2 → Topic `/camera/points`。

✅ 地板和手臂的點落在正確位置。歪掉 → 查 optical frame（04 的經驗：把 `optical_frame_id` 改成 `camera_link` 試試）。

## 步驟 4：MoveIt 接上點雲

重開 Setup Assistant，選 **Edit Existing MoveIt Configuration Package** → 載入 `r005_moveit_config` → **Perception** 頁：

| 欄位 | 填 |
| --- | --- |
| Sensor plugin | Point Cloud |
| Point Cloud Topic | `/camera/points` |
| Max Range | 2.0 |
| Padding Offset | 0.1 |
| Max Update Rate | 1.0 |

Generate 之後 `config/sensors_3d.yaml` 會出現。再確認 move_group 有 OctoMap 參數：

```bash
cat ~/ros2_ws/src/r005_moveit_config/config/sensors_3d.yaml
grep -rn "octomap" ~/ros2_ws/src/r005_moveit_config/
```

⚠️ 沒看到 `octomap_frame`、`octomap_resolution`：照官方教學在 move_group 參數加 `octomap_frame: world`（或 `base_link`）、`octomap_resolution: 0.025`。

```bash
cd ~/ros2_ws && rb
```

## 步驟 5：放箱子，看手臂繞（過關）

```bash
pkill -9 -f "gz sim"
ros2 launch r005_arm one_arm.launch.py                        # A
ros2 launch r005_moveit_config move_group.launch.py           # B
ros2 launch r005_moveit_config moveit_rviz.launch.py          # C
ros2 param set /move_group use_sim_time true                  # D
```

在手臂和目標中間生一個箱子（和學習手冊的紅球同一招）：

```bash
ros2 run ros_gz_sim create -name wall -x 0.35 -y 0.0 -z 0.15 -string '<sdf version="1.9"><model name="wall"><static>true</static><link name="l"><collision name="c"><geometry><box><size>0.05 0.4 0.3</size></box></geometry></collision><visual name="v"><geometry><box><size>0.05 0.4 0.3</size></box></geometry></visual></link></model></sdf>'
```

RViz 裡會長出一堆小方塊（OctoMap）。把目標拖到箱子後面 → Plan。

✅ **過關**：軌跡從箱子上面或旁邊繞過去。把箱子移走（`gz` 介面刪掉）再規劃，路徑變直。📸 `11-1_沒箱子.png`、`11-2_有箱子繞過.png`

再跑 10 的 `r005_goto.py` 一次，確認 Python 下指令也會繞。

---

## 12/21 實際做法（照這個做）

### 0. DDS：mirrored 模式要用 Fast DDS

點雲一張約 1 MB。WSL 是 mirrored 時，CycloneDDS（只走 lo）**小訊息過得去、大訊息過不去**（`/camera/camera_info`、`/clock` 有數字，`/camera/points` 沒有）。換 Fast DDS 就過了：它在同一台電腦上走共享記憶體，不經過網路。

**每個終端機**（包括開 launch 的那個）都先打：

```bash
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

結果：`ros2 topic hz /camera/points` 約 2 Hz（Gazebo RTF 約 60%，加上渲染深度影像，所以不到設定的 10 Hz；OctoMap 每秒更新 1 次，夠用）。

### 1. 自己的世界檔（`empty.sdf` 沒有感測器外掛）

`~/ros2_ws/src/r005_arm/worlds/r005.sdf`：Physics、UserCommands、SceneBroadcaster、**Sensors（ogre2）**、太陽、地板。
`CMakeLists.txt` 的 `install(DIRECTORY ...)` 加 `worlds`；`one_arm_moveit.launch.py` 的 `gz_args` 改成 `os.path.join(pkg, 'worlds', 'r005.sdf') + ' -r'`。

### 2. 相機加在 `r005_arm.urdf`，bridge 加 4 個 topic

URDF 就是上面步驟 1 那段，**只改一個地方**：`<optical_frame_id>camera_link</optical_frame_id>`（不是 `camera_link_optical`）。
原因：Gazebo 的點雲座標是照 `camera_link`（X 朝前）算的，標成 optical frame（Z 朝前）會被 RViz 多轉一次，整片地板立起來。

bridge（`one_arm_moveit.launch.py`）：`/camera/points`、`/camera/image`、`/camera/depth_image`、`/camera/camera_info`。

### 3. MoveIt 吃點雲：不用重跑 Setup Assistant

新增 `r005_moveit_config/config/sensors_3d.yaml`：

```yaml
sensors:
  - camera_points
camera_points:
  sensor_plugin: occupancy_map_monitor/PointCloudOctomapUpdater
  point_cloud_topic: /camera/points
  max_range: 2.0
  point_subsample: 1
  padding_offset: 0.1
  padding_scale: 1.0
  max_update_rate: 1.0
  filtered_cloud_topic: /camera/filtered_points
```

`start_all.launch.py`：

```python
moveit_config = MoveItConfigsBuilder(
    'r005_arm', package_name='r005_moveit_config'
).sensors_3d(file_path='config/sensors_3d.yaml').to_moveit_configs()
...
parameters=[moveit_config.to_dict(), {'use_sim_time': True,
            'octomap_frame': 'world', 'octomap_resolution': 0.025, 'max_range': 2.0}],
```

新增了檔案 → `rb`。RViz 會長出紫色小方塊（OctoMap）；手臂周圍空一圈 = MoveIt 把自己扣掉了（`padding_offset`）。地板也是方塊，正常。

### 4. 過關測試：手臂要先伸出去

手臂直立時 joint1 轉 90° 是原地轉，碰不到東西，測不出來。

1. RViz → Joints 分頁（**單位是度**）：joint1 0、joint2 −14.6、joint3 −83.1、joint4 0.8、joint5 −83.3、joint6 −179.3（10 加練夾爪朝下的姿勢）→ Plan & Execute
2. 放柱子：

```bash
ros2 run ros_gz_sim create -name post -x 0.22 -y 0.22 -z 0.2 -string '<sdf version="1.9"><model name="post"><static>true</static><link name="l"><collision name="c"><geometry><box><size>0.1 0.1 0.4</size></box></geometry></collision><visual name="v"><geometry><box><size>0.1 0.1 0.4</size></box></geometry><material><diffuse>1 0.3 0 1</diffuse></material></visual></link></model></sdf>'
```

3. Clear octomap → 等 3 秒 → joint1 改 90 → Plan：✅ 軌跡繞過柱子
4. 對照：Gazebo 刪掉 `post` → Clear octomap → 再 Plan，軌跡變成平掃

📸 12/21：[60 點雲立起來](<../screenshots/60_避障_卡關_點雲整片立起來.png>)、[61 對齊](<../screenshots/61_避障_點雲對齊.png>)、[62 OctoMap](<../screenshots/62_避障_OctoMap出現_手臂自己被扣掉.png>)、[63 柱子](<../screenshots/63_避障_柱子進入OctoMap.png>)、[64 軌跡越過柱子](<../screenshots/64_避障_規劃軌跡越過柱子.png>)、[65 影片](<../screenshots/65_避障_規劃並執行繞過柱子.mp4>)、對照組 [66 沒柱子軌跡平掃](<../screenshots/66_避障_對照組_沒柱子軌跡平掃.png>)、[67 影片](<../screenshots/67_避障_對照組_沒柱子規劃並執行.mp4>)

相機只看得到柱子朝向它的那一面，OctoMap 只長出一片「牆」。這次夠用；要更完整可以多架一顆相機，或把相機裝到手上（eye-in-hand）讓它邊動邊掃，可以當加練比較。

### 為什麼避障用固定相機，不用末端的 ESP32 鏡頭

| | 固定深度相機（eye-to-hand） | 末端 ESP32-S3 CAM（eye-in-hand） |
| --- | --- | --- |
| 有沒有距離 | 有，每個點都是 3D | 沒有，只有 2D 畫面 → 做不了 OctoMap |
| 看到的範圍 | 整個工作區 | 只有手前面一小塊，背後的箱子看不到 |
| 用在 | 11 避障 | 12 辨識、13 夾取對準 |

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| `gz topic -l` 沒有 camera | world 沒載 Sensors 外掛（`empty.sdf` 不一定有） | 改用 04 教材的 world 檔，或在 world 加 `gz-sim-sensors-system` 外掛 |
| 12/21 `gz topic -l` 有 `/camera/points`，`ros2 topic hz` 沒數字 | WSL mirrored + CycloneDDS：大訊息（點雲約 1 MB）過不去；`camera_info`、`clock` 這種小的有數字 | 所有終端機改 Fast DDS（實際做法第 0 節）→ 約 2 Hz |
| 12/21 `ros2: error: unrecognized arguments: --no-daemon` | `ros2 topic hz` 沒有這個參數（只有 `topic list` 這類有） | 拿掉 `--no-daemon` |
| 12/21 RViz 點雲整片立起來 | `optical_frame_id` 標成 `camera_link_optical`，但 Gazebo 點雲是照 `camera_link` 算的 | 改成 `camera_link`，重開 launch（URDF 既有檔，不用 `rb`） |
| 12/21 把 `install(DIRECTORY ...)` 貼進終端機 → `syntax error` | 那是 `CMakeLists.txt` 的內容，不是指令 | 用 `sed` 改檔，或 VS Code 開檔改；`bash` 區塊才貼終端機 |
| 12/21 Joints 分頁填弧度沒反應 | RViz Joints 分頁單位是**度** | 角度 = 弧度 × 57.3 |
| 12/21 手臂直立時轉 joint1 測不出避障 | 直立時手臂在底座正上方，原地轉碰不到柱子 | 先伸到正前方（實際做法第 4 節）再轉 |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 10 r005 接 MoveIt](10-r005-moveit.md) · [12 物體辨識 →](12-object-detection.md) · [指令網站](https://rekisss.github.io/bot/)
