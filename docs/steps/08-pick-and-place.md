# 08｜Pick & Place 夾取放置（2026-10-17 ～ 10-18）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 07 MoveIt 2 軌跡規劃](07-moveit.md) · [09 自己的手臂 r005_arm：SolidWorks → URDF → RViz → Gazebo 雙臂 →](09-r005-arm.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：把「找方塊 → 走過去 → 夾 → 搬 → 放」寫成劇本，讓教材手臂自己做完。
> - **為什麼要做**：把 06 的 IK 和 07 的 MoveIt 合起來，完成第一個真正有用的任務。
> - **看不懂先複習**：[10 Pick & Place](../basics.md#ch10)、[4 座標相減](../basics.md#ch4)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**目標**：讓教材手臂夾起桌上的 `red_box`，放到 (0.30, 0.30)。
**結果**：方塊最後在 (0.30, 0.31)，誤差約 1 cm；方塊偏航約 1.02 rad，代表是被夾著轉過去，不是被推過去。

分工：**我寫的 IK 決定夾爪朝向（水平），MoveIt 負責規劃不撞的路徑。**

---

## 步驟 1：找方塊在哪

Gazebo 右邊 Entity Tree：

1. 點 `red_box` → Model 面板展開 `Pose`，記 x、y、z
2. 點 `mogi_arm`，記底座位置

| 物體 | 世界座標 |
| --- | --- |
| `red_box` | (0.50, 0, 1.06) |
| `mogi_arm` 底座 | (0, 0, 1.04) |

手臂眼中的方塊 = 方塊 − 底座 = **(0.50, 0, 0.02)**。Gazebo 用世界座標，MoveIt 用 `base_link`，所以要相減。

## 步驟 2：先算可達性

| 夾法 | c（肩到手腕） | 結果 |
| --- | --- | --- |
| 夾爪朝下 | ≈ 0.509 | ❌ 超過 0.45 |
| 夾爪水平，從後方伸過去 | ≈ 0.335 | ✅ |

所以一定要水平夾。MoveIt 的 position-only 模式不管朝向，可能給朝下的姿勢，所以朝向交給自己的 IK。

## 步驟 3：寫動作劇本

| 步驟 | TCP 位置 | 夾爪 |
| --- | --- | --- |
| 張開 | — | open |
| ① 預備點 | (0.38, 0, 0.02)，方塊後方 12 cm | 開 |
| ② 伸過去 | (0.50, 0, 0.02) | 開 |
| ③ 夾住 | 不動 | 閉合 |
| ④ 抬起 | (0.45, 0, 0.15) | 閉合 |
| ⑤ 移到放置點 | (0.30, 0.30, 0.15) | 閉合 |
| ⑥ 放下 | (0.30, 0.30, 0.03) | 閉合 |
| ⑦ 放開 | — | open |
| ⑧ 退開 | (0.25, 0.25, 0.15) | 開 |

## 步驟 4：`pick_place.py`

```bash
code ~/ros2_ws/src/Week-9-10-Simple-arm/bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/pick_place.py
```

```python
#!/usr/bin/env python3
import time
import rclpy
from rclpy.logging import get_logger
from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

# 借用 Session 4 修好的 IK
from bme_ros2_simple_arm_py.test_inverse_kinematics import inverse_kinematics


def plan_and_execute(robot, component, logger):
    plan_result = component.plan()
    if plan_result:
        robot.execute(plan_result.trajectory, controllers=[])
        return True
    logger.error('規劃失敗')
    return False


def move_arm(robot, arm, logger, x, y, z):
    # ① 自己的 IK：算出「夾爪水平」的 4 個關節角度（回傳 6 個，取前 4 個）
    angles = inverse_kinematics([x, y, z], 'open', 0)[:4]
    # ② 交給 MoveIt 規劃一條不撞的路過去
    goal = RobotState(robot.get_robot_model())
    goal.set_joint_group_positions('arm', angles)
    goal.update()
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=goal)
    return plan_and_execute(robot, arm, logger)


def set_gripper(robot, gripper, logger, name):
    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(configuration_name=name)   # Setup Assistant 的 open / closed
    return plan_and_execute(robot, gripper, logger)


def main():
    rclpy.init()
    logger = get_logger('pick_place')
    robot = MoveItPy(node_name='pick_place')
    arm = robot.get_planning_component('arm')
    gripper = robot.get_planning_component('gripper')

    steps = [
        ('張開夾爪',     'gripper', 'open'),
        ('① 預備點',     'arm',     [0.38, 0.0, 0.02]),
        ('② 伸過去',     'arm',     [0.50, 0.0, 0.02]),
        ('③ 夾住',       'gripper', 'closed'),
        ('④ 抬起',       'arm',     [0.45, 0.0, 0.15]),
        ('⑤ 移到放置點', 'arm',     [0.30, 0.30, 0.15]),
        ('⑥ 放下',       'arm',     [0.30, 0.30, 0.03]),
        ('⑦ 放開',       'gripper', 'open'),
        ('⑧ 退開',       'arm',     [0.25, 0.25, 0.15]),
    ]

    for label, part, target in steps:
        logger.info(label)
        if part == 'arm':
            ok = move_arm(robot, arm, logger, target[0], target[1], target[2])
        else:
            ok = set_gripper(robot, gripper, logger, target)
        if not ok:
            logger.error(f'在「{label}」停下來了')
            break
        time.sleep(0.5)

    logger.info('完成')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

## 步驟 5：註冊和 launch

`setup.py` 的 `console_scripts` 加：

```python
'pick_place = bme_ros2_simple_arm_py.pick_place:main',
```

`moveit_config/launch/pick_place.launch.py`：和 `moveit_py_demo.launch.py` 一樣，只把 `executable` 改成 `pick_place`。

## 步驟 6：build 並執行

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
armstart                                    # 終端機 1：start_all
armpick                                     # 終端機 2：pick_place
```

只看重點：

```bash
ros2 launch bme_ros2_simple_arm_moveit_config pick_place.launch.py 2>&1 | grep -E "pick_place|Error|error|ERROR"
```

跑之前先猜會卡在哪：方塊滑掉（夾力不夠）、夾爪撞桌面（MoveIt 不知道有桌子）、方塊被推走（太快）。

## 步驟 7：第一次失敗，修夾爪

log：手臂 8 個動作都 `SUCCEEDED`，但

```
③ 夾住
[ERROR] No predefined joint state found for target name 'closed'
```

原因：Setup Assistant 第 6 頁的 `closed` 沒按到 Save，夾爪從頭到尾都張開。

修法：不靠預設姿勢，直接給手指位置（之後也方便微調夾力）：

```python
def set_gripper(robot, gripper, logger, width):
    # width = 每根手指離中心的距離（公尺）；0.04 全開，越小夾越緊
    goal = RobotState(robot.get_robot_model())
    goal.set_joint_group_positions('gripper', [width, width])
    goal.update()
    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(robot_state=goal)
    return plan_and_execute(robot, gripper, logger)
```

steps 裡的 `'open'` 改成 `0.04`、`'closed'` 改成 `0`。閉合目標設 0（在方塊裡面），手指碰到後會一直出力，靠摩擦力夾住。這是開迴路施力，第 7 階段要換成感測回饋。

## 步驟 8：驗證

Gazebo 點 `red_box` 看 Pose：(0.30, 0.31)。✅ **Pick & place 完成（10/18）**

```bash
ws && git add . && git commit -m "W3: pick and place red_box"
```

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| 手臂完全沒動，方塊在原地 | 某一步失敗就停了 | 用 grep 看停在哪 |
| `No predefined joint state ... 'closed'` | Setup Assistant 姿勢沒存 | 步驟 7 直接給數字 |
| 停在「① 預備點」 | IK 角度超出關節限制 | 先算可達性 |
| 什麼都沒印 | 沒 build，找不到 `pick_place` | `rb` |
| 方塊滑掉 | 夾力不夠 | 閉合目標往 0 或負一點 |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 07 MoveIt 2 軌跡規劃](07-moveit.md) · [09 自己的手臂 r005_arm：SolidWorks → URDF → RViz → Gazebo 雙臂 →](09-r005-arm.md) · [指令網站](https://rekisss.github.io/bot/)
