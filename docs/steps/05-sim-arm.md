# 05｜模擬手臂（MOGI Week 9-10 Session 1-3，2026-10-13）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 04 Gazebo 感測器](04-sensors.md) · [06 逆運動學 IK →](06-inverse-kinematics.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：把教材的簡單手臂組起來，裝上 ros2_control 讓關節真的會動，再試著用夾爪夾東西。
> - **為什麼要做**：小車換成手臂；學會控制器怎麼推動關節。
> - **看不懂先複習**：[7 ros2_control](../basics.md#ch7)、[4 URDF](../basics.md#ch4)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


教材：[MOGI-ROS Week-9-10-Simple-arm](https://github.com/MOGI-ROS/Week-9-10-Simple-arm)
（Week 7-8 移動機器人導航整週跳過，手臂用不到。）

**過關條件（階段 3）**：簡單手臂在 Gazebo 裡動起來。這天還多做了夾取和接觸感測器。

> 檔案位置：`~/ros2_ws/src/Week-9-10-Simple-arm/bme_ros2_simple_arm/`
> 程式碼以教材為準，這裡記操作順序、指令和我卡住的地方。

---

## 步驟 0：下載教材、裝控制器套件

```bash
cd ~/ros2_ws/src
git clone -b starter-branch https://github.com/MOGI-ROS/Week-9-10-Simple-arm
sudo apt install ros-jazzy-ros2-controllers ros-jazzy-ros2controlcli ros-jazzy-rqt-joint-trajectory-controller
cd ~/ros2_ws && rb
```

少了這些套件，控制器會報 `Loader not found`，`ros2 control` 指令也不存在。

## Session 1：用 joint 和 link 組出手臂

在 `urdf/mogi_arm.xacro` 依序組：`base_link` → `shoulder_pan` → `shoulder_lift` → `elbow` → `wrist` → `gripper_base` → 左右手指（prismatic）。

```bash
ros2 launch bme_ros2_simple_arm check_urdf.launch.py     # RViz 拉滑桿檢查
```

這時用的 `joint_state_publisher_gui` 只是讓 RViz 顯示假角度，手臂在 Gazebo 裡不會真的動。

## Session 2：ros2_control 讓手臂真的動

1. URDF 加 `<ros2_control>` 區塊（每個關節的 command / state interface）。
2. `.gazebo` 加 `gz_ros2_control` 外掛，並在 xacro 裡 include。
3. `config/controller_position.yaml` 設 `arm_controller`、`gripper_controller`、`joint_state_broadcaster`。
4. 開模擬：

```bash
ros2 launch bme_ros2_simple_arm spawn_robot.launch.py
```

log 要出現 `Configured and activated arm_controller` 和 `joint_state_broadcaster`。

5. 檢查控制器：

```bash
ros2 control list_controllers          # 三個都要 active
```

6. 用控制面板推手臂：

```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller --force-discover
```

選 `/controller_manager` → `arm_controller` → 紅色電源鈕按成綠色 → 拉滑桿。

7. 不用滑桿，直接下指令（2 秒內轉到指定角度）：

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_joint, left_finger_joint, right_finger_joint], points: [{positions: [0.5, 0.3, 0.8, 0.4, 0.04, 0.04], time_from_start: {sec: 2}}]}"
```

`joint_names` 要和 `controller_position.yaml` 的清單一模一樣（數量、順序）。

8. 換 3D 模型：改 `<visual>` 的 mesh 就好，`<collision>` 保留簡單形狀。

## Session 3-1：用摩擦力夾起方塊

照順序一次動一個滑桿：

| 步驟 | 操作 |
| --- | --- |
| ① 張開 | `left_finger`、`right_finger` 拉到 0.04 |
| ② 對準 | `shoulder_pan` 轉向物體 |
| ③ 伸下去 | 調 `shoulder_lift`、`elbow`、`wrist`，讓夾爪套住物體 |
| ④ 夾緊 | 兩根手指慢慢往 0 拉，碰到就停 |
| ⑤ 舉起 | `shoulder_lift` 往回拉 |

Gazebo 用滾輪放大、右鍵拖曳換角度，從側面看比較好抓高度。

## Session 3-2：左手指的接觸感測器

1. `mogi_arm.xacro`：`</robot>` 上一行加

```xml
<gazebo reference="left_finger">
  <sensor name="sensor_contact" type="contact">
    <contact>
      <collision>left_finger_collision</collision>
      <topic>/contact_left_finger</topic>
    </contact>
    <always_on>1</always_on>
    <update_rate>100</update_rate>
  </sensor>
</gazebo>
```

`left_finger_collision` 是 Gazebo 自動取的名字（link 名 + `_collision`）。

2. `config/gz_bridge.yaml` 最後面加（`-` 和其他項目對齊）：

```yaml
- ros_topic_name: "/contact_left_finger"
  gz_topic_name: "/contact_left_finger"
  ros_type_name: "ros_gz_interfaces/msg/Contacts"
  gz_type_name: "gz.msgs.Contacts"
  direction: "GZ_TO_ROS"
```

3. 重開模擬，夾東西時看：

```bash
ros2 topic echo /contact_left_finger
```

**讀數**：`body_1_wrench`（手指受力）和 `body_2_wrench`（物體受力）正負相反，就是牛頓第三定律。例如 x = −0.106、z = +0.160，合力約 0.19 N。

**發現**：判斷「有沒有碰到」很可靠，但 force 數值跳很大，之後的力控要改看關節 effort。

✅ **階段 3 過關（10/13）**

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| 改了完全沒反應、電腦很卡（CPU 95%）、新手臂生到怪地方 | 舊 Gazebo 沒關乾淨，在背景空轉 | `ps aux \| grep "gz sim"` 查，`pkill -9 -f "gz sim"` 清 |
| `Could not contact service /controller_manager/...` | URDF 少 `<ros2_control>`、`.gazebo` 沒 include，或殭屍 Gazebo | `grep -n ros2_control`、`grep -n include` 檢查，再清殭屍 |
| `qt_gui_main() found no plugin matching` | rqt 還沒掃到新外掛 | 加 `--force-discover` |
| `XML parsing error: mismatched tag` | 刪東西時多刪或少刪 `</gazebo>` | 對照開關標籤 |
| XML 屬性連在一起報錯 | 屬性之間少空格 | `name="a" type="b"` 中間要有空格 |
| 檔案貼到一半 | 長檔案貼不完整 | 貼完用 `tail -3 檔案` 確認結尾 |
| xacro:include 重複 | 同一行貼了兩次 | 刪掉一行 |
| YAML 讀不到 | 縮排不對 | `-` 和其他項目對齊，底下多縮 2 格 |
| 在終端機貼 XML / Python | 該貼到檔案裡 | 指令標「🖥️ 終端機」、程式標「📄 檔案」 |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 04 Gazebo 感測器](04-sensors.md) · [06 逆運動學 IK →](06-inverse-kinematics.md) · [指令網站](https://rekisss.github.io/bot/)
