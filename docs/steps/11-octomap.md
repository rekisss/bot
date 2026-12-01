# 11｜深度相機避障：點雲 → OctoMap → MoveIt 自己繞

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 10 r005 接 MoveIt](10-r005-moveit.md) · [12 物體辨識 →](12-object-detection.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：在手臂旁架一顆深度相機，把它看到的點變成「哪裡被佔住」的方塊地圖，MoveIt 就會自己繞開。
> - **為什麼要做**：07 是我「告訴」MoveIt 哪裡有箱子；這步改成相機「看到」就避開，才是真的會看。
> - **看不懂先複習**：[12.1 OctoMap](../basics.md#ch12)、[6 深度相機](../basics.md#ch6)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件**：在 Gazebo 放一個箱子擋路，**沒有用程式加障礙物**，手臂規劃時自己繞過去。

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

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| `gz topic -l` 沒有 camera | world 沒載 Sensors 外掛（`empty.sdf` 不一定有） | 改用 04 教材的 world 檔，或在 world 加 `gz-sim-sensors-system` 外掛 |
| （做的時候遇到就補上） | | |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 10 r005 接 MoveIt](10-r005-moveit.md) · [12 物體辨識 →](12-object-detection.md) · [指令網站](https://rekisss.github.io/bot/)
