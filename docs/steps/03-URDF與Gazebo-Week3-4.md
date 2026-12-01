# 03｜URDF 與 Gazebo（MOGI Week 3-4，2026-10 上旬）

> 🧭 [總操作手冊](../操作手冊.md) · [步驟總覽](README.md) · [← 02 ROS 2 基礎](02-ROS2基礎-Week1-2.md) · [04 Gazebo 感測器 →](04-感測器-Week5-6.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：用文字檔（URDF）描述一台小車的零件和輪子，放進模擬器，用鍵盤開它。
> - **為什麼要做**：學會「描述機器人身體 → 放進模擬器 → 下指令讓它動」這整套流程，手臂也是一樣做法。
> - **看不懂先複習**：[4 URDF 和座標](../從零看懂.md#ch4)、[5 Gazebo 和 RViz](../從零看懂.md#ch5)（完全新手從 [從零看懂](../從零看懂.md) 第 1 章開始）


教材：[MOGI-ROS Week-3-4-Gazebo-basics](https://github.com/MOGI-ROS/Week-3-4-Gazebo-basics)
課程套件：`~/ros2_ws/src/Week-3-4-Gazebo-basics/bme_gazebo_basics/`（比 repo 根目錄多一層）

**做一台機器人的順序永遠是：寫 URDF → RViz 檢查 → 丟進 Gazebo → 裝外掛 → 接 Bridge → 下指令。**

**過關條件**：用鍵盤在 Gazebo 裡開自己寫的小車，RViz 同步看到。

---

## 步驟 0：下載教材

```bash
cd ~/ros2_ws/src
git clone -b starter-branch https://github.com/MOGI-ROS/Week-3-4-Gazebo-basics
git clone https://github.com/MOGI-ROS/mogi_trajectory_server      # 之後的 launch 都會用到
cd ~/ros2_ws && rb
```

`starter-branch` 是給學生從頭做的版本；`main` 是完成版，卡住時拿來對照。

## 步驟 1：只開世界

```bash
ros2 launch bme_gazebo_basics world.launch.py world:=empty.sdf
```

要用教材的家具模型時：

1. 下載教材提供的 `gazebo_models`，解壓到 `~/gazebo_models`
2. `~/.bashrc` 加 `export GZ_SIM_RESOURCE_PATH=~/gazebo_models`
3. 教材 `world.launch.py` 裡寫死的 `/home/david/gazebo_models` 改成 `os.path.expanduser("~/gazebo_models")`

## 步驟 2：寫 URDF

從 `base_footprint` → `base_link` 開始，一次加一個 joint + link。新東西一律貼在 `</robot>` 的**上一行**。

URDF 只有兩個積木：

| 積木 | 內容 | 常用設定 |
| --- | --- | --- |
| `<link>` 零件 | `<visual>` 外觀、`<collision>` 碰撞、`<inertial>` 質量 | `box`、`cylinder`、`sphere`、`mesh`（STL） |
| `<joint>` 關節 | `parent` → `child`、`origin` 裝在哪、`axis` 繞哪軸 | `fixed` / `continuous` / `revolute` / `prismatic` |

- 單位一律公尺、公斤、弧度（1.5707 = 90°）。
- 圓柱預設直立，要躺下變輪子就用 `rpy` 轉 90°。
- 萬向球的碰撞半徑略小一點（0.0499），避免卡進地板。

## 步驟 3：檢查結構

```bash
cd ~/ros2_ws/src/Week-3-4-Gazebo-basics/bme_gazebo_basics/urdf
xacro mogi_bot.urdf > /tmp/out.urdf && check_urdf /tmp/out.urdf
```

印出零件樹，沒有錯誤才往下。

## 步驟 4：RViz 看

```bash
ros2 launch bme_gazebo_basics check_urdf.launch.py
```

拖關節滑桿；左下 **Add → TF** 看每個零件的座標軸。輪子是圓柱，轉了看不出來，要看 TF 軸。

上色：URDF 開頭加 `<xacro:include filename="$(find bme_gazebo_basics)/urdf/materials.xacro" />`，link 裡用 `<material name="orange"/>`。

## 步驟 5：丟進 Gazebo

```bash
ros2 launch bme_gazebo_basics spawn_robot.launch.py world:=empty.sdf
```

log 要出現 `Entity creation successful`。

## 步驟 6：裝 DiffDrive 外掛

`mogi_bot.gazebo` 寫差速驅動外掛，joint 名字、輪距（0.3）、輪徑（0.1）要和 URDF 一致；URDF 用 `<xacro:include>` 引用它。

## 步驟 7：接 Bridge

launch 加 `parameter_bridge`。格式：

```
/cmd_vel  @  geometry_msgs/msg/Twist  @  gz.msgs.Twist
 topic        ROS 型別                    Gazebo 型別
```

| 符號 | 方向 |
| --- | --- |
| `@` | 雙向 |
| `[` | 只 Gazebo → ROS（例：`/clock`） |
| `]` | 只 ROS → Gazebo |

## 步驟 8：鍵盤開車

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

點這個終端機、**切英文輸入**：`i` 前進、`,` 後退、`j`/`l` 原地轉、`k` 停、`q`/`z` 加減速。

## 步驟 9：調摩擦力

在 `.gazebo` 加 `<gazebo reference="left_wheel">` 設 `mu1`/`mu2`：輪子 0.2 抓地、車身 0.000002 滑順。沒設的話萬向球會拖住車身，有些鍵按了車不動。

## 常用指令

```bash
ros2 launch bme_gazebo_basics world.launch.py world:=empty.sdf
ros2 launch bme_gazebo_basics check_urdf.launch.py
ros2 launch bme_gazebo_basics spawn_robot.launch.py world:=empty.sdf rviz:=false
ros2 run rqt_tf_tree rqt_tf_tree --force-discover     # 看零件樹
gz topic -l                                            # Gazebo 端有哪些 topic
gz model --list                                        # Gazebo 裡有哪些模型
```

> 改了 URDF 或 `.gazebo`，Gazebo 裡的車要重新生：整個 launch `Ctrl+C`、Gazebo 視窗也關掉再開。

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| `Unable to find uri[model://cardboard_box]` | 沒有離線模型庫 | 步驟 1 的 `~/gazebo_models` |
| launch 裡 `KeyError: 'GZ_SIM_RESOURCE_PATH'` 或 `/home/david` | 教材寫死作者路徑 | `os.environ.get(..., "")`、`os.path.expanduser` |
| `junk after document element: line N` | 有東西貼在 `</robot>` 後面 | 搬進 `<robot>` 裡 |
| `parent link [base_footprint] ... not found` | 加 include 時蓋掉那行 | 補回 `<link name="base_footprint"></link>` |
| `Waiting messages on topic [robot_description]` 無限重複 | robot_state_publisher 掛了 | 往上找第一個 Error，通常是 URDF 錯 |
| `ros2 node list` 是空的 | daemon 卡住 | `ros2 daemon stop && ros2 daemon start` |
| `gz topic -l` 只有 `/cmd_vel` | Gazebo 程式互相找不到 | `export GZ_IP=127.0.0.1`，全部重開 |
| teleop 按了沒反應 | 輸入法是中文或沒點到視窗 | 切英文、點終端機 |
| teleop 有跳字但車不動 | 萬向球摩擦太大 | 步驟 9 |
| launch 找不到 `mogi_trajectory_server` | 沒 clone | 步驟 0 |

---

> 🧭 [總操作手冊](../操作手冊.md) · [步驟總覽](README.md) · [← 02 ROS 2 基礎](02-ROS2基礎-Week1-2.md) · [04 Gazebo 感測器 →](04-感測器-Week5-6.md) · [指令網站](https://rekisss.github.io/bot/)
