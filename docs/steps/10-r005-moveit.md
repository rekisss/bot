# 10｜r005_arm 接上 MoveIt

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 09 自己的手臂](09-r005-arm.md) · [11 深度相機避障 →](11-octomap.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：讓 MoveIt 也能控制 r005：加一個手尖的點、換成 MoveIt 吃的控制器、用精靈產生設定，最後用 Python 下座標。
> - **為什麼要做**：之後的避障、辨識、夾取全都靠 MoveIt 規劃，r005 一定要先接上。
> - **看不懂先複習**：[9 MoveIt](../basics.md#ch9)、[7 兩種控制器](../basics.md#ch7)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件**：用 Python 下一個座標，r005 在 Gazebo 裡走過去（RViz 和 Gazebo 同步）。

> **進度（12/05）**：步驟 1–7 ✅（RViz 規劃 `ready` ↔ `home`，Gazebo 跟著走）；剩步驟 8 Python。實際做法和下面原本的規劃有幾處不同：沒有修雙臂（步驟 0），直接用單臂；`one_arm_moveit.launch.py` 用 `.replace('controllers.yaml', 'controllers_moveit.yaml')` 換控制器；tool0 = 0.0125 m；一鍵啟動用 `ros2 launch r005_moveit_config start_all.launch.py`。

**為什麼先做這步**：之後的避障（11）、辨識夾取（12）都要靠 MoveIt 規劃路徑。教材手臂已經會了（[07](07-moveit.md)），這步是把同一套搬到自己的 6 軸手臂。

**策略**：MoveIt 先只接**一支手臂、不加命名空間**。雙臂 + 命名空間 + MoveIt 很容易打架，等單臂跑通再說。

> 標 ⚠️ 的地方是依之前紀錄推測的名字，先跑旁邊的查詢指令，以查到的為準。

---

## 步驟 0：先修雙臂的重複 robot_state_publisher（15 分鐘）

```bash
pkill -9 -f "gz sim"
ros2 launch r005_arm two_arms.launch.py      # 終端機 A
ros2 node list | grep robot_state_publisher  # 終端機 B
```

看到 `/arm_a/robot_state_publisher` 出現兩次 = 有重複。

```bash
grep -n "robot_state_publisher" ~/ros2_ws/src/r005_arm/launch/two_arms.launch.py
```

迴圈裡應該只能有**一個** `Node(package='robot_state_publisher', ...)`。加 RViz 時（09 的 ⑤）很可能多貼了一個帶 `frame_prefix` 的版本：把 `frame_prefix` 那行搬進原本那個 Node 的 `parameters`，刪掉另一個。

✅ 重開後每支手臂只剩一個 `robot_state_publisher`，兩支照樣能跳舞。

## 步驟 1：確認 r005 的零件和關節名字

```bash
cd ~/ros2_ws/src/r005_arm/urdf
grep -o '<link name="[^"]*"' r005_arm.urdf
grep -o '<joint name="[^"]*" type="[^"]*"' r005_arm.urdf
```

記下來：第一個 link（底座，⚠️ 通常叫 `base_link`）、最後一個 link（⚠️ 可能是 `link6`）、6 個關節 `joint1`～`joint6`。

## 步驟 2：加末端座標點 tool0

跟教材手臂的 `end_effector_link` 一樣，是一個沒有形狀的點，MoveIt 用它當「手尖」。

`r005_arm.urdf` 的 `</robot>` 上面加：

```xml
<joint name="tool0_joint" type="fixed">
  <parent link="link6"/>            <!-- ⚠️ 換成步驟 1 查到的最後一個 link -->
  <child link="tool0"/>
  <origin xyz="0 0 0.05" rpy="0 0 0"/>   <!-- ⚠️ 手尖離最後關節多遠，從 SolidWorks 量 -->
</joint>
<link name="tool0"/>
```

```bash
check_urdf ~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf | tail -5   # 沒有就 sudo apt install liburdfdom-tools
```

✅ 樹狀圖最下面出現 `tool0`。

## 步驟 3：控制器換成 MoveIt 用的那種

現在的 `arm_controller` 是 ForwardCommandController（直接給角度），MoveIt 要的是 **JointTrajectoryController**（給一整條軌跡）。另外開一份設定，不動原本雙臂跳舞用的：

`~/ros2_ws/src/r005_arm/config/controllers_moveit.yaml`

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    use_sim_time: true
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController

arm_controller:
  ros__parameters:
    joints: [joint1, joint2, joint3, joint4, joint5, joint6]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    allow_partial_joints_goal: true
```

## 步驟 4：單臂 launch `one_arm.launch.py`

不改 URDF 檔，在 launch 裡把命名空間拿掉、換成新的控制器設定。

`~/ros2_ws/src/r005_arm/launch/one_arm.launch.py`

```python
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('r005_arm')
    with open(os.path.join(pkg, 'urdf', 'r005_arm.urdf')) as f:
        urdf = f.read()

    # 拿掉門牌、改用 MoveIt 版控制器
    urdf = urdf.replace('<ros><namespace>/arm_a</namespace></ros>', '')
    urdf = urdf.replace('config/controllers.yaml', 'config/controllers_moveit.yaml')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': 'empty.sdf -r'}.items())

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', '/robot_description', '-name', 'r005']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'arm_controller']),
    ])
```

⚠️ 第一個 `replace` 要和你 URDF 裡那行**一模一樣**（空白也算）。先查：

```bash
grep -n "namespace" ~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf
```

build 並測試：

```bash
cd ~/ros2_ws && rb
pkill -9 -f "gz sim"
ros2 launch r005_arm one_arm.launch.py                       # 終端機 A
ros2 control list_controllers                                # 終端機 B：兩個都 active
ros2 action list | grep follow_joint_trajectory              # 要看到 /arm_controller/follow_joint_trajectory
```

✅ 有 `follow_joint_trajectory` = MoveIt 可以接了。

## 步驟 5：Setup Assistant 產生 r005_moveit_config

```bash
ros2 run moveit_setup_assistant moveit_setup_assistant
```

照 [07 的 W1 步驟 3](07-moveit.md) 一頁一頁做，r005 不一樣的地方：

| 頁 | r005 的填法 |
| --- | --- |
| Load | `~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf` |
| Self-Collisions | Generate（URDF 改過就要重做） |
| Planning Groups | 只建 `arm`：Kinematic Chain，Base `base_link`、Tip `tool0`，solver KDL。**還沒有夾爪，不建 gripper** |
| Robot Poses | `home`：6 個關節都 0；再存一個 `ready`（手臂彎著、不是直的），每個都按 Save |
| End Effectors | 跳過（沒夾爪） |
| ROS 2 Controllers | 確認叫 `arm_controller`，類型 JointTrajectoryController |
| MoveIt Controllers | FollowJointTrajectory |
| Configuration Files | 存到 `~/ros2_ws/src/r005_moveit_config` → Generate |

6 軸可以控制方向，**不用**加 `position_only_ik`。

## 步驟 6：修設定檔

和 07 一樣的四處，幾乎一定要改：

| 錯誤關鍵字 | 檔案 | 改法 |
| --- | --- | --- |
| `expected [double] got [integer]` | `joint_limits.yaml` | 整數改小數 |
| `No acceleration limit was defined` | `joint_limits.yaml` | 每個關節 `has_acceleration_limits: true`、`max_acceleration: 3.14` |
| `Unable to identify any set of controllers` | `moveit_controllers.yaml` | 補 `action_ns: follow_joint_trajectory`、`default: true` |
| `Didn't receive robot state` | 執行時 | `ros2 param set /move_group use_sim_time true` |

```bash
cd ~/ros2_ws && rb
```

## 步驟 7：RViz 拖球規劃

```bash
pkill -9 -f "gz sim"
ros2 launch r005_arm one_arm.launch.py                                   # 終端機 A
ros2 launch r005_moveit_config move_group.launch.py                      # 終端機 B
ros2 launch r005_moveit_config moveit_rviz.launch.py                     # 終端機 C
ros2 param set /move_group use_sim_time true                             # 終端機 D
```

拖末端的球 → Plan & Execute。

✅ RViz 和 Gazebo 的 r005 一起動到目標。📸 截圖：`10-1_r005_MoveIt規劃.png`

小實驗：Goal State 選 `home` / `ready` 來回切；把球拖到很遠看它失敗。

## 步驟 8：Python 下座標（過關）

照 [07 的 W2](07-moveit.md) 做一個 `r005_goto.py`，差別：

- Planning group 叫 `arm`，末端叫 `tool0`
- 放在新套件 `~/ros2_ws/src/r005_apps`（`ros2 pkg create --build-type ament_python r005_apps --dependencies rclpy`），不要放進教材資料夾
- launch 檔照 `moveit_py_demo.launch.py` 抄，`MoveItConfigsBuilder("r005_arm", package_name="r005_moveit_config")`

先只給位置、方向用目前的，搆得到再加方向。

✅ **過關**：Python 給 (x, y, z)，手臂走過去，程式印出規劃成功。📸 錄影：`10-2_r005_goto.mp4`

> 12/07 過關：走到 (0.3, 0, 0.4)，`status SUCCEEDED`。程式備份在 [`ws/r005_apps`](../../ws/r005_apps/)。
>
> 結束時 `exit code -11` 是 MoveItPy 關閉時的已知問題 → `rclpy.shutdown()` 前加 `robot.shutdown()`。

### 加練：夾爪朝下（姿態限制）

只給位置的話，手腕轉成什麼角度都算「到了」，所以 J4、J6 會亂扭。加一個**姿態限制**：tool0 的 z 軸朝正下方。

🧠 先自己算，再寫程式：

| 題目 | 怎麼想 | 答案（12/07 自己算出） |
| --- | --- | --- |
| 朝下的四元數 | 歸零時 tool0 和 world 同方向（TF 驗證：`[0,0,0,1]`、位置 0.738 = 各節長度總和）。繞 x 軸轉 180°：q = [u·sin(θ/2), cos(θ/2)]，u = (1,0,0) | `[1, 0, 0, 0]` |
| 目標 z 最高多少 | 朝下時手腕在目標正上方 0.049+0.0765+0.0125 = 0.138 m；肩高 0.167 m；大臂＋小臂 0.433 m → √(0.3² + (z−0.029)²) ≤ 0.433 | z ≤ 0.341，取 **0.28**（別貼上限） |
| J2 + J3 + J5 | 三個軸互相平行（都繞 −y），平行軸的轉角直接相加；從朝上翻到朝下要轉 180° | **±π ≈ ±3.14**（J4 若翻 180°，符號會反） |

程式改法（`r005_goto.py`）：

```python
ORI_DOWN = [1.0, 0.0, 0.0, 0.0]          # 放檔案最外層，所有函式都讀得到

goal = construct_link_constraint(
    link_name='tool0', source_frame='world',
    cartesian_position=[x, y, z], cartesian_position_tolerance=0.005,
    orientation=ORI_DOWN, orientation_tolerance=0.02,
)
```

`main()` 拿到 `arm` 之後加 `time.sleep(2.0)`，等 MoveIt 跟控制器連上線（原本是 `add_box` 剛好拖了 1 秒）。

驗證：

```bash
ros2 run tf2_ros tf2_echo world tool0        # 位置 ≈ (0.3, 0, 0.28)；四元數 ≈ ±[1, 0, 0, 0]（q 和 −q 是同一個姿態）
ros2 topic echo /joint_states --once         # J2 + J3 + J5 ≈ ±3.14，順便看 J4
```

狀態（12/08）：規劃成功（OMPL 0.03 秒），執行那次 Gazebo 因 GPU 斷線沒開起來 → 待重跑對答案。

**✅ 過關（12/21）**：Gazebo 正常時重跑，三個預測全部對到。

```
$ ros2 run tf2_ros tf2_echo world tool0
- Translation: [0.299, 0.003, 0.278]
- Rotation: in Quaternion (xyzw) [1.000, -0.005, -0.009, -0.007]
- Rotation: in RPY (degree) [-179.213, 1.003, -0.602]

$ ros2 topic echo /joint_states --once
position: [0.0026, -0.2550, -1.4500, 0.0141, -1.4539, -3.1301]   # joint1～6（rad）
```

| 項目 | 自己的預測 | 實際 | 差多少 |
| --- | --- | --- | --- |
| tool0 位置 | (0.3, 0, 0.28) | (0.299, 0.003, 0.278) | 1～3 mm |
| 四元數 | ±[1, 0, 0, 0] | [1.000, −0.005, −0.009, −0.007] | 很接近 |
| RPY | 繞 x 轉 180° | (−179.2°, 1.0°, −0.6°) | 都在 1° 左右 |
| J2 + J3 + J5 | ±π ≈ ±3.14 | −0.2550 − 1.4500 − 1.4539 = **−3.1589** | 0.017 rad ≈ 1.0° |

為什麼不是剛好：

- **姿態限制是一個範圍**：`orientation_tolerance=0.02` rad ≈ 1.15°。實際偏差 roll 0.79°（0.014 rad）、pitch 1.00°（0.018 rad）、yaw 0.60°（0.011 rad），三個都在範圍內，MoveIt 找到「夠接近」就停
- **位置限制是一顆 5 mm 的小球**（`cartesian_position_tolerance=0.005`），所以差 1～3 mm
- **J2 + J3 + J5 差的 1.0° 剛好就是 pitch 的 1.003°**：三個平行軸（都繞 −y）轉角相加 = 夾爪繞 y 的總轉角，所以「相加不剛好是 π」和「pitch 不剛好是 0」是同一件事，兩個量互相驗證
- J4 = 0.014 rad（0.8°），幾乎沒翻；J6 = −3.130 rad（約 −179°）：手腕最後一軸自己轉了半圈。🧠 留一題給自己：只限制「z 軸朝下」時，J6 轉多少都還朝下嗎？為什麼 MoveIt 會選 −π 附近？（提示：四元數 [1,0,0,0] 也限制了 x、y 軸的方向）

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| r005 整支倒地（12/05） | URDF 沒有 `<ros2_control>`、底座沒鎖在 world | URDF 加 `world` + `world_joint`（fixed）、`<ros2_control>`、`gz_ros2_control` 外掛；單臂 `one_arm.launch.py` |
| 換控制器後 RViz 手臂變白、`waiting for service /controller_manager` | CMakeLists 沒 install `config/` | `install(DIRECTORY urdf meshes launch rviz config ...)` 重新 build |
| `START_STATE_IN_COLLISION`：`base_link - link1, link1 - link2…` | 沒按 Generate Collision Matrix（SRDF 的 `disable_collisions` = 0） | Setup Assistant 編輯 → Self-Collisions 產生 → 只勾 SRDF 重新產生 |
| `moveit_controllers.yaml` 的 `joints: []` | 精靈漏填 | 手動填 joint1～6、加 `default: true` |
| `joint_limits.yaml` 的 `max_acceleration: 0` | 精靈預設 | `has_acceleration_limits: true`、`max_acceleration: 3.14` |
| `Invalid Trajectory: start point deviates … joint1` | Plan 時手臂還在動 | `trajectory_execution.allowed_start_tolerance: 0.05`；或用 Plan & Execute |
| `waitForExecution timed out` → `CONTROL_FAILED`（控制器其實走完） | Gazebo RTF 約 63% | `allowed_execution_duration_scaling: 3.0`、`allowed_goal_duration_margin: 2.0` |
| `Didn't receive robot state … latest received state has time 300` | move_group 用真實時間（use_sim_time 沒設或重開後消失） | `r005_moveit_config/launch/start_all.launch.py` 把 `use_sim_time: True` 寫死 |
| `r005_goto` 結束時 `process has died … exit code -11`（12/07） | MoveItPy 關閉時的已知問題，手臂其實走完了 | `rclpy.shutdown()` 前加 `robot.shutdown()` |
| spawner `Controller already loaded` → `Failed to configure controller`（12/07） | 背景還有舊的 Gazebo | 開 `start_all` 前先跑 `~/clean.sh`（pkill gz sim、gz_ros2_control、move_group、rviz2、pendant_bridge、ros2 daemon） |
| `NameError: name 'target' / 'ORI_DOWN' is not defined`（12/07） | 變數名字前後不一致，或定義在別的函式裡（作用域） | 共用常數放檔案最外層、不縮排；`grep -n "名字" 檔案` 找 |
| 規劃成功、執行時 `Action client not connected to action server: arm_controller/follow_joint_trajectory`（12/08） | ① 程式太快，還沒連上；② 控制器根本不在 | ① `main()` 拿到 arm 後 `time.sleep(2.0)`；② `ros2 action list \| grep follow` 是空的 → start_all／Gazebo 沒在跑 |
| Gazebo 印 `D3D12: Removing Device`、`failed to create drisw screen` → `Switch controller timed out` → 被 SIGKILL；`list_controllers` 卡住、`tf2_echo` 說 world 不存在（12/08） | WSL 跟 Windows 顯示卡的連線斷了 | PowerShell `wsl --shutdown`；還不行就重開 Windows。檢查：`ps aux \| grep "gz sim" \| grep -v grep` |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 09 自己的手臂](09-r005-arm.md) · [11 深度相機避障 →](11-octomap.md) · [指令網站](https://rekisss.github.io/bot/)
