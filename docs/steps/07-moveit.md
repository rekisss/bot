# 07｜MoveIt 2 軌跡規劃（2026-10-15 ～ 10-17）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 06 逆運動學 IK](06-inverse-kinematics.md) · [08 Pick & Place 夾取放置 →](08-pick-and-place.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：用 MoveIt 讓手臂自己規劃路線：先在 RViz 拖球，再用 Python 下座標，還加了障礙物。
> - **為什麼要做**：不用自己算每一步怎麼動、會不會撞，交給「手臂的導航 App」。
> - **看不懂先複習**：[9 MoveIt](../basics.md#ch9)、[7 控制器](../basics.md#ch7)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件（階段 4）**：用 Python 下座標讓手臂走過去；加障礙物後 MoveIt 會拒絕穿過去。

對象：MOGI 教材的 4 軸手臂（`mogi_arm`）。設定套件：`~/ros2_ws/src/Week-9-10-Simple-arm/bme_ros2_simple_arm_moveit_config/`

| | 自己寫 IK | MoveIt |
| --- | --- | --- |
| 給目標 | 程式裡打座標 | 拖一顆球，或 Python 下座標 |
| 算角度 | 自己推的三角函數 | KDL 數值解 |
| 避障 | 沒有 | 會檢查碰撞 |
| 路徑 | 直接跳到終點 | 規劃整條軌跡，依 joint_limits 加減速 |

---

## W0：先跑 Panda 示範建立感覺（可選）

```bash
sudo apt install ros-jazzy-moveit ros-jazzy-moveit-resources-panda-moveit-config
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

RViz 拖手臂末端的彩色球 → MotionPlanning 面板的 **Planning** 分頁按 Plan → Execute。

Plan 一直失敗：Goal State 選 `<random valid>` 試試；拖到手臂變紅色代表目標撞到自己或搆不到。

## W1：MoveIt Setup Assistant（10/15）

### 步驟 1：先在 URDF 加末端座標點

`urdf/mogi_arm.xacro`，在 `gripper_base_joint` 的 `</joint>` 下面插入：

```xml
<joint name="end_effector_joint" type="fixed">
  <parent link="gripper_base"/>
  <child link="end_effector_link"/>
  <origin xyz="0.0 0.0 0.07" rpy="0.0 0.0 0.0"/>
</joint>

<link name="end_effector_link"/>
```

空的 link：沒有形狀和重量，只是一個座標點（TCP）。

### 步驟 2：控制器拆成兩個

`config/controller_position.yaml` 裡分成 `arm_controller`（4 個手臂關節）和 `gripper_controller`（2 根手指）。名字要和第 9、10 頁一致。

### 步驟 3：開 Setup Assistant 一頁一頁做

```bash
ros2 run moveit_setup_assistant moveit_setup_assistant
```

| 頁 | 做什麼 |
| --- | --- |
| 1 | Create New MoveIt Configuration Package |
| 2 | Load 手臂的 xacro |
| 3 | Self-Collisions → Generate Collision Matrix（URDF 改過一定要重新產生） |
| 4 | Virtual Joints（手臂已固定在 world 可跳過） |
| 5 | Planning Groups：`arm`（Kinematic Chain，Base `base_link`、Tip `end_effector_link`，solver KDL）；`gripper`（兩根手指的 joint） |
| 6 | Robot Poses：`home`（arm 全 0，直直朝上）、`open`（gripper 兩指 0.04）、`closed`（0.01）。**每個都要按 Save** |
| 7 | End Effectors：Name `gripper`、Group `gripper`、Parent Link `end_effector_link`、Parent Group `arm` |
| 8 | Passive Joints：跳過 |
| 9 | ROS 2 Controllers：Auto Add JointTrajectoryController，確認叫 `arm_controller`、`gripper_controller` |
| 10 | MoveIt Controllers：Auto Add FollowJointsTrajectory |
| 最後 | Author Info 填名字和 email → Configuration Files → Generate |

4 軸手臂做不到大部分的末端朝向，所以在產生的 `config/kinematics.yaml` 加 `position_only_ik: True`。

### 步驟 4：修設定檔（幾乎一定要改這四處）

| 錯誤訊息關鍵字 | 檔案 | 改法 |
| --- | --- | --- |
| `expected [double] got [integer]` | `joint_limits.yaml` | 整數改小數，例如 `4` → `4.0` |
| `No acceleration limit was defined` | `joint_limits.yaml` | 每個關節加 `has_acceleration_limits: true`、`max_acceleration: 3.14` |
| `Unable to identify any set of controllers` | `moveit_controllers.yaml` | 每個 controller 補 `action_ns: follow_joint_trajectory`、`default: true` |
| `Didn't receive robot state` | （執行時） | 另開終端機 `ros2 param set /move_group use_sim_time true` |

### 步驟 5：三個終端機啟動

```bash
ros2 launch bme_ros2_simple_arm spawn_robot.launch.py rviz:=False
ros2 launch bme_ros2_simple_arm_moveit_config move_group.launch.py
ros2 launch bme_ros2_simple_arm_moveit_config moveit_rviz.launch.py
ros2 param set /move_group use_sim_time true
```

### 步驟 6：RViz 規劃

1. 左下 MotionPlanning 面板（沒有就 Panels → 勾 MotionPlanning）
2. 拖末端的彩色球，出現橘色半透明的目標手臂
3. Planning 分頁按 **Plan & Execute**

✅ **RViz 和 Gazebo 的手臂一起動到目標（10/15）**

一直重播的殘影是軌跡動畫，不是錯誤：Displays → MotionPlanning → Planned Path → 取消 Loop Animation、Show Trail。

小實驗：
- 把球拖到很遠 → Plan 失敗（就是 IK 的 `math domain error`）
- Goal State 選 `home` → 手臂回到直立
- Planning Group 選 `gripper` → Goal State 選 `open` / `closed`

## W2：用 Python 控制（moveit_py，10/16）

### 步驟 1：確認有裝

```bash
python3 -c "from moveit.planning import MoveItPy; print('OK')"
# 沒有就：sudo apt install ros-jazzy-moveit-py
```

### 步驟 2：新增 4 個檔案

| 檔案 | 位置 | 作用 |
| --- | --- | --- |
| `moveit_py.yaml` | `moveit_config/config/` | 告訴 MoveItPy 用哪個規劃器（OMPL） |
| `moveit_py_demo.py` | `bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/` | 我的程式 |
| `setup.py` | `bme_ros2_simple_arm_py/` | 註冊 `moveit_py_demo` |
| `moveit_py_demo.launch.py` | `moveit_config/launch/` | 把 URDF、SRDF、kinematics、controllers 一次餵給程式 |

`moveit_py_demo.py` 第一版：

```python
#!/usr/bin/env python3
import time
import rclpy
from rclpy.logging import get_logger
from moveit.planning import MoveItPy
from moveit.core.kinematic_constraints import construct_link_constraint


def plan_and_execute(robot, arm, logger):
    logger.info('規劃中...')
    plan_result = arm.plan()
    if plan_result:
        logger.info('規劃成功，執行！')
        robot.execute(plan_result.trajectory, controllers=[])
    else:
        logger.error('規劃失敗')


def main():
    rclpy.init()
    logger = get_logger('moveit_py_demo')
    robot = MoveItPy(node_name='moveit_py_demo')
    arm = robot.get_planning_component('arm')

    # ① 回到 home
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name='home')
    plan_and_execute(robot, arm, logger)
    time.sleep(1.0)

    # ② TCP 去一個座標（只管位置，容許 1 cm）
    target = construct_link_constraint(
        link_name='end_effector_link',
        source_frame='base_link',
        cartesian_position=[0.35, 0.0, 0.15],
        cartesian_position_tolerance=0.01,
    )
    arm.set_start_state_to_current_state()
    arm.set_goal_state(motion_plan_constraints=[target])
    plan_and_execute(robot, arm, logger)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

不用 Pose 的原因：Pose 含朝向，4 軸手臂大多做不到。

launch 檔的寫法（pick_place 那支一樣，只改 `executable`）：

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('mogi_arm', package_name='bme_ros2_simple_arm_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .moveit_cpp(file_path='config/moveit_py.yaml')
        .to_moveit_configs()
    )
    return LaunchDescription([
        Node(
            package='bme_ros2_simple_arm_py',
            executable='moveit_py_demo',
            output='screen',
            parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
        )
    ])
```

### 步驟 3：build 並執行

MoveItPy 自己就是一個小型 move_group，所以**要關掉 move_group 那個終端機**，只留 Gazebo。

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch bme_ros2_simple_arm_moveit_config moveit_py_demo.launch.py
```

### 步驟 4：依序走 3 個點 + 加障礙物

把程式改成迴圈走 `[0.35, 0, 0.15]`、`[0, 0.35, 0.15]`、`[-0.3, 0, 0.25]`，並在第一個點放一個 8 cm 方塊：

```python
add_box(robot, 'box1', 0.35, 0.0, 0.15, 0.08, 0.08, 0.08)
```

只看重點輸出：

```bash
ros2 launch bme_ros2_simple_arm_moveit_config moveit_py_demo.launch.py 2>&1 | grep -E "前往|規劃"
```

結果：

| 目標 | 結果 | 耗時 |
| --- | --- | --- |
| (0.35, 0, 0.15) | ❌ 規劃失敗（被箱子佔住） | 約 1 秒 |
| (0, 0.35, 0.15) | ✅ | 約 0.02 秒 |
| (−0.3, 0, 0.25) | ✅ | 約 0.02 秒 |

規劃「卡很久才失敗」通常代表目標被擋住或到不了。

✅ **階段 4 過關（10/16）**

## W2.5：一鍵啟動和綽號

### `start_all.launch.py`

把「Gazebo → 等 5 秒 → move_group + RViz」包成一支 launch，`use_sim_time` 直接寫在參數、RViz 直接餵 `robot_description_semantic`，用 `TimerAction(period=5.0, ...)` 控制順序。新增後 build 一次：

```bash
colcon build --symlink-install --packages-select bme_ros2_simple_arm_moveit_config
ros2 launch bme_ros2_simple_arm_moveit_config start_all.launch.py
```

之後只要兩個終端機：1 跑 `start_all`，2 跑自己的程式（可以一直重跑）。

### `~/.bashrc` 綽號

```bash
alias ws='cd ~/ros2_ws/src/Week-9-10-Simple-arm'
alias armstart='ros2 launch bme_ros2_simple_arm_moveit_config start_all.launch.py'
alias armpick='ros2 launch bme_ros2_simple_arm_moveit_config pick_place.launch.py'
alias nodes='ros2 node list'
```

VS Code 存檔後分頁標題的 ● 要消失；再 `source ~/.bashrc`，用 `alias | grep arm` 確認。

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| Plan 一直 Failed | move_group 沒在跑 | `ros2 node list` 找 `/move_group` |
| `Didn't receive robot state` | 時間不同步 | `use_sim_time true` |
| RViz 拿不到 SRDF | 沒餵 `robot_description_semantic` | start_all 裡直接給 |
| Setup Assistant 看不到 `end_effector_link` | URDF 改了沒重讀 | 關掉重開，重新產生碰撞矩陣 |
| 貼上的指令亂掉 | 游標前面還有字 | 先 `Ctrl+C` 清空，一次貼一行 |
| 殘留的 node 一堆 | 沒關乾淨 | PowerShell 跑 `wsl --shutdown`，重開 Ubuntu |
| 綽號沒生效 | VS Code 沒存檔 | 確認 ●消失，`source ~/.bashrc` |
| Gazebo 很卡 | `.bashrc` 有 `LIBGL_ALWAYS_SOFTWARE=1`（用 CPU 畫） | 能跑就先不動；卡的話在那行前面加 `#` 試試 |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 06 逆運動學 IK](06-inverse-kinematics.md) · [08 Pick & Place 夾取放置 →](08-pick-and-place.md) · [指令網站](https://rekisss.github.io/bot/)
