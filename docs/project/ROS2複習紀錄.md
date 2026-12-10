# ROS 2 複習紀錄

開始日期：2026-12-04　｜　五輪全部完成：2026-12-05

複習方式：**先猜 → 再跑 → 考自己**。每一輪都用自己以前寫過的程式來複習，不是重看教材。
檔案位置：WSL `~/ros2_ws`（桌面 `專題/03_WSL_ros2_ws` 是備份），總覽看 `00_學習地圖_README.md`。

## 複習路線

| 輪 | 主題 | 用哪個檔案 | 狀態 |
|---|---|---|---|
| 1 | node / topic / launch | `src/bme_ros2_tutorials_py`、`_bringup` | ✅ 12/05 重考：第 1 輪的 4 個觀念全對 |
| 2 | service、parameter | 同上 | ✅（parameter 讀取時機還要再練） |
| 3 | URDF、TF、RViz vs Gazebo | `src/Week-3-4-Gazebo-basics` | ✅ 實驗 A、B、C 完成 |
| 4 | 感測器三步驟、gz_bridge、EKF | `src/Week-5-6-Gazebo-sensors` | ✅ 截圖 17–22（IMU 軸向、TF 老大還要再練） |
| 5 | ros2_control、IK、MoveIt | `src/r005_arm`、`IK練習_兩桿手臂/`、`src/Week-9-10-Simple-arm` | ✅ 修好 r005 站起來、IK 手算、MoveIt 規劃執行（截圖 23–33；3-3 Gazebo 待補） |

**下一步（專題）：** 步驟 10 r005 MoveIt → `arm_controller` 換成 JointTrajectoryController + 用 MoveIt Setup Assistant 建 `r005_moveit_config`

## ⚠️ 待加強

### 🔁 還沒掌握（下次再考）
- **parameter 讀取時機**：`get_parameter` 寫在 callback 裡 → 每次重讀，改了馬上生效；寫在 `__init__` 只讀一次 → 改了**不會**生效。看的是「寫在哪」。（12/05 重考 Q5 錯）
- **IMU 正負號看軸向**：支撐力永遠「往上推」。z 軸朝上 → +9.8；z 軸朝下（夾爪朝下）→ -9.8。（12/05 重考 Q7 錯；自己講出「朝上是正的」，講到一半）
- **TF 只能有一個老大**：兩個 node 發同一段 TF → 跳來跳去 / TF 衝突，要關掉一個。不會「重疊」或「自動挑」。（12/05 重考 Q8 錯）
- **acos 是「反餘弦」不是「a × cos」**：acos(c) 問「哪個角度的 cos 是 c？」，acos(0) = 90°。a 開頭的三角函數（acos、asin、atan2）都是「給值、求角度」。（第 5 輪 IK 手算）
- **robot_state_publisher 一支手臂只要 1 個**：關節不是 node。（第 5 輪猜 9 個）
- **MoveIt 接不上 r005 的原因是控制器，不是軸向**：MoveIt 送「整條路線」（FollowJointTrajectory），ForwardCommandController 只聽得懂「6 個角度」→ 要換 JointTrajectoryController。（第 5 輪：自己答成「教材在同一平面、r005 軸向不同」）

### ✅ 已掌握
- topic 接不起來 → 看名稱和訊息型別；node 名稱不同沒關係
- remap 是「改名」不是「複製」
- 拿掉 `rclpy.spin` → 程式直接結束（timer 也一樣）
- `No executable found` → `setup.py` 的 `entry_points`
- 每個 link 都是一個 TF frame，沒有形狀的也算
- IK 兩組解（手肘上 / 下）、FK 驗算
- MoveIt（KDL）選離目前姿勢最近的解 ≈ 自己寫的 `pick_closest`

---

## 待加強重考（2026-12-05）：5/8（63%）

| # | 觀念 | 結果 | 我選的 → 正確答案 |
|---|---|---|---|
| 1 | topic 型別不同收不到 | ✅ | — |
| 2 | remap 改名不是複製 | ✅ | — |
| 3 | 沒 spin → timer callback 不會跑 | ✅ | — |
| 4 | No executable → entry_points | ✅ | — |
| 5 | `__init__` 讀一次的參數，param set 後 | ❌ | 馬上生效 → **不會生效** |
| 6 | r005 + world 的 frame 數 | ✅ | 8 個 |
| 7 | IMU z 軸朝下時的 z 值 | ❌ | +9.8 → **-9.8** |
| 8 | 兩個 node 發同一段 TF | ❌ | 兩支手臂重疊 → **跳來跳去 / TF 衝突，關掉一個** |

**進步：** 第 1 輪測驗 1/5，這次第 1 輪的 4 個觀念**全對**。

---

## 第 5 輪：ros2_control、IK、MoveIt（2026-12-05）✅

### 白話重點：ros2_control = 手臂的神經系統
- **controller_manager**（總管）：管理所有控制器
- **joint_state_broadcaster**（回報員）：一直回報各關節現在幾度 → `/joint_states`
- **arm_controller**（執行者）：r005 用 **ForwardCommandController**，給 6 個角度就直接轉發給關節，**不規劃路線**

| | 比喻 | r005 | 數量 |
|---|---|---|---|
| **command interface** | 🎮 遙控器按鈕：能下命令的 | 每個關節：位置 | 6 |
| **state interface** | 📊 儀表板：會回報的 | 每個關節：位置 + 速度 | 12 |

- `[claimed]` = 這顆按鈕被 `arm_controller` 拿走了。一顆按鈕只能給一個控制器（跟 TF 一個老大同道理）。

### 卡關 → 解法：r005 雙臂倒在地上 🐛 → ✅
- 現象：`two_arms.launch.py` 開起來，兩支手臂**整支躺平**（📸 23、24）
- 猜：C. 手臂出現但軟趴趴倒下 ✅
- 自己打開 URDF 確認：**沒有 `<ros2_control>`**（檔案只有 177 行）
- 兩個原因：

| 現象 | 原因 | 解法 |
|---|---|---|
| 關節軟掉 | 沒有 `<ros2_control>` → 沒有馬達撐住關節 | URDF 最下面加 `<ros2_control>`（6 關節，命令=位置）+ `<gazebo>` 的 `gz_ros2_control` 外掛 |
| **底座也翻倒** | `base_link` 沒有鎖在任何東西上 | URDF 最上面加 `<link name="world"/>` + `world_joint`（fixed）→ 焊死在地上 |

- 另外發現 `two_arms.launch.py` 每支手臂開了**兩個** `robot_state_publisher`（2 × 2 = 4 個搶著發）→ 改用新的 `one_arm.launch.py`，每樣東西只開一個
- 改好的檔案：`桌面/專題/r005_更新/`（urdf、launch/one_arm.launch.py、package.xml），也同步到 GitHub `ws/r005_arm/`
- 套用：
```bash
cp ~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf ~/ros2_ws/src/r005_arm/urdf/r005_arm.urdf.bak   # 備份
cp -r /mnt/c/Users/User/Desktop/專題/r005_更新/* ~/ros2_ws/src/r005_arm/
pkill -9 -f "gz sim"; cd ~/ros2_ws && colcon build --packages-select r005_arm && source install/setup.bash
ros2 launch r005_arm one_arm.launch.py
```
- 猜：站起來 ✅ → **手臂站起來，兩個控制器 active**（📸 25）

### 檢查（📸 26）
```bash
ros2 node list                          # robot_state_publisher 只有 1 個（猜 9 個 ❌）
ros2 control list_controllers           # joint_state_broadcaster、arm_controller 都 active
ros2 control list_hardware_interfaces   # command 6 個 [claimed]、state 12 個
```

### 實驗：用遙控器讓手臂動
```bash
ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.5, 0.3, -0.3, 0.0, 0.3, 0.0]}"
```
- 6 個數字 = joint1～joint6 的目標角度（**弧度**，0.5 rad ≈ 29°）
- 結果：手臂彎下來（📸 27）。看起來是「慢慢」轉 → 那是 Gazebo 模擬關節轉動要時間，**不是控制器規劃路線**。

**只給 5 個數字：**
- 猜：前 5 個關節照著動 ❌
- 驗證方法：不要用眼睛猜，看儀表板 `ros2 topic echo /joint_states --once`（📸 28）
- 結果：joint1 還是 **0.4999** → 5 個數字的指令**整包被拒絕**
- 原因：少一個關節的角度，控制器亂補可能讓手臂甩出去 → **寧可不動，也不要亂動**（安全設計）

### IK 手算 ⚠️ 必須自己懂（📸 29、30 手寫推導）
兩桿手臂 L1 = L2 = 1，目標 (1, 1)：

| 步驟 | 自己算的 | |
|---|---|---|
| c2 = (1+1−1−1)/(2·1·1) | 0 | ✅ |
| q2 = ±acos(0) | 寫成 ±a(1) ❌ → 正確 **±90°** | acos 是反餘弦，不是 a × cos |
| 為什麼 ± | 順時針 / 逆時針 | 🟡 精確說法：手肘往上彎或往下彎，指尖碰同一點 |
| atan2(1, 1) | 45° | ✅ |
| atan2(sin90°, 1+cos90°) = atan2(1, 1) | 45° | ✅ |
| q1 = 45° − 45° | **0°** | ✅ |
| FK 驗算 x = cos0° + cos90° | 1 | ✅ |
| FK 驗算 y = sin0° + sin90° | 先寫 0，自己改成 **1** | ✅ (1, 1) 驗算成功 |

- 畫面：q1 = 0°、q2 = 90° → 第一節平放，第二節往上 90°，像 **L 字**
- 自己再試（選做）：q2 = −90° → q1 應該是 90°，倒 L

### MoveIt：拖目標 → Plan → Execute ✅（教材手臂）
```bash
pkill -9 -f "gz sim"; ros2 node list
ros2 launch bme_ros2_simple_arm_moveit_config start_all.launch.py   # 自己寫的：Gazebo + move_group + RViz
```
- RViz：拖末端互動標記 → 橘色半透明 = 目標 → Plan → Execute
- 錄影：目標拖到左上 → 執行；再拖到右下 → Plan & Execute → 狀態 **Executed**（📸 31、32、33 錄影）
- 📸 待補：3-3 Gazebo 手臂走到位

**猜：MoveIt 會選手肘往上還是往下？** → 猜往上 ✅（兩次都往上）
- 但原因不是「永遠選往上」：`kinematics.yaml` 用 **KDL**（數值解），從**目前姿勢**出發一步步逼近，找到最近的那組 → 手臂本來手肘朝上，所以找到朝上
- 跟自己寫的 `pick_closest`（選轉最少的）是同一個想法

| | 自己手算 | MoveIt（KDL） |
|---|---|---|
| 方法 | 解析解：公式直接算 | 數值解：從目前姿勢逼近 |
| 兩組解 | 都算出來，再 `pick_closest` | 只找離目前最近的一組 |

**問：r005 現在能直接接 MoveIt 嗎？**
- 自己答：不行 ✅，原因說「教材手臂都在同一平面、只有底座旋轉；r005 的軸不只一個方向」
- 軸向觀察是對的：

| | 教材手臂（4 軸） | r005（6 軸） |
|---|---|---|
| 底座 | 繞 z | joint1 繞 z |
| 中間 | 肩、肘、腕繞同一軸，同一平面彎 | joint2、3 繞 y |
| 手腕 | — | joint4 繞 z（扭轉）、joint5 繞 y、joint6 繞 z（扭轉） |

  → 影響的是 **IK**：教材手臂可以手算；6 軸 + 扭轉手算很難，所以 MoveIt 用 KDL 數值解，6 軸對它沒問題
- **真正接不上的原因：控制器聽不懂。** MoveIt 送「一整條帶時間的路線」（FollowJointTrajectory），ForwardCommandController 只聽得懂「6 個角度」。（比喻：寄行程表給只看單一地址的司機）
- 要改：① `controllers.yaml` 的 `arm_controller` 換成 `JointTrajectoryController`；② MoveIt Setup Assistant 建 `r005_moveit_config`（SRDF 規劃群組、kinematics、控制器對應）→ 操作手冊步驟 10
- 說法修正：關節是「**繞一根軸轉**」，不是「在某個平面上」

---

## 第 1 輪：node / topic / launch（2026-12-04）

### 白話重點
- **node**：一支正在跑的程式。
- **topic**：廣播頻道。publisher 負責「發」，subscriber 負責「收」。
- 兩邊要接得起來，**topic 名稱**和**訊息型別**兩個都要一樣（node 名稱不用一樣）。
- **launch 檔**：一張開機清單，一個指令開好幾個 node，還可以順便改設定（例如 remap）。
- **remap**：把程式裡寫死的 topic 名稱換掉。`remappings=[("topic", "another_topic")]` 之後，資料只會出現在 `/another_topic`。

### 自己的比喻（subscriber_oop.py 的註解）
- `rclpy.spin(node)` = 待在家等門鈴 → 沒有 spin，程式跑完就結束，callback 永遠不會被叫到。
- callback = 門鈴響了，`msg` 就是收到的東西。

### 這次發現
- `publisher_oop.py` 名字有 oop，但其實沒用 class，是 `while rclpy.ok()` + `time.sleep(0.5)`。
- ROS 2 正規寫法：`self.create_timer(0.5, self.callback)` + `rclpy.spin()`，node 才能同時處理 timer、訂閱、service。
- Python 套件新增程式後，一定要在 `setup.py` 的 `entry_points` 註冊，再 `colcon build`，不然會出現 `No executable found`。

### 動手練習
```bash
ros2 launch bme_ros2_tutorials_bringup publisher_subscriber.launch.py   # 終端機 1
ros2 topic list                                                         # 終端機 2（一行一行貼）
ros2 topic info /topic
ros2 topic info /another_topic
```
- 預測：`/topic` 收不到東西，資料都在 `/another_topic` → ✅ 正確
  - `/topic` → `Unknown topic`；`/another_topic` → Publisher 1、Subscription 1

### 操作上學到的
- `ros2 topic echo` 會一直跑，要 **Ctrl+C** 才停 → 一次只貼一行。
- 想知道 topic 有沒有接上，用 `ros2 topic info <topic>`。
- `echo` 開著時它自己也算一個 subscriber。
- `topic list` 有不認識的 topic → 別的終端機還有程式在跑，`ros2 node list` 查。

### 測驗（5 題）— 第一次：1/5（20%）→ 12/05 重考 1–4 題觀念全對 ✅

| # | 題目 | 我選的 | 正確答案 |
|---|---|---|---|
| 1 | topic 收不到的原因 | ❌ node 名稱不一樣 | 訊息型別不一樣 |
| 2 | remap 後 echo /topic | ❌ 兩個 topic 都有 | 什麼都沒有 |
| 3 | 拿掉 spin | ❌ 一直重複印 | 直接結束 |
| 4 | No executable found | ❌ 檔名不能有底線 | setup.py 沒註冊 |
| 5 | while + sleep 的 OOP 寫法 | ✅ create_timer + spin | — |

### 回家作業（選做）
把 `publisher_oop.py` 改成真正的 OOP 版（class + create_timer）。

---

## 第 2 輪：service、parameter（2026-12-04）✅

### 白話重點
- **topic = 廣播**，**service = 打電話**（一問一答）。
- **parameter = node 身上的旋鈕**。
- `.srv` 檔：`---` 上面是問題、下面是答案。`CustomCalc.srv`：`a`、`b` → `result`。

### 自己的比喻
- `wait_for_service` = 客服還沒上班就一直等；`call_async` = 拿到取件單
- service callback 一定要 `return response`
- `declare_parameter` = 裝旋鈕；`get_parameter` = 讀旋鈕

### 實驗 C：launch 檔設定 parameter ✅（踩坑後修好）
- `file 'publisher_param.launch.py' was not found in the share directory` → 檔案放在 `launch/` 外面，沒被 install
- **廚房比喻**：`src/` = 廚房、`install/` = 出餐口、`colcon build` = 端菜、`ros2 launch` = 客人只看出餐口
- 修法：`mv` 進 `launch/` → `colcon build` → `source` → 成功印出 `Hello_from_launch`
- 記住：新增檔案一定要重新 build；檔案要放在 CMakeLists 有 install 的資料夾

### 實驗 B：執行中轉旋鈕 ❌ 猜錯 → 學到
- `ros2 param set /my_publisher published_text Patrick` → 下一秒就變 `Patrick: 86`（計數器沒歸零 = 沒重開）
- 因為 `get_parameter` 寫在 timer_callback 裡，每秒重讀。寫在 `__init__` 就不會變。

### 實驗 A：先開 client、後開 server ✅
- client 每 1 秒印 waiting → server 一開就接通 → `3 + 5 = 8` → client 自己結束，server 繼續開

| | topic | service |
|---|---|---|
| 比喻 | 廣播 | 打電話 |
| 對方不在 | 照發 | client 一直等 |
| 次數 | 一直發 | 一問一答 |

---

## 第 3 輪：URDF、TF、RViz vs Gazebo（2026-12-05）✅

### 白話重點
- **URDF** = 零件清單 + 組裝說明：`<link>` 零件、`<joint>` 怎麼接
- joint：**fixed**（焊死）、**continuous**（無限轉）、**revolute**（有角度限制）
- **TF** = 座標家族樹

### 意外插曲：開起來是手臂 🐛
- 殘留的 `robot_state_publisher`（Dec04 開的，`pts/7`）一直發手臂的 `/robot_description`
- `pkill -f robot_state_publisher` → 正常。**開新模擬前先 `ros2 node list`。**

### 實驗 A：滑桿 2 條 ✅ 猜對
- 滑桿數 = 不是 fixed 的 joint 數。r005 有 6 個 revolute → 6 條。（📸 14）

### 實驗 B：TF 樹 ❌ 猜 3 個 → 實際 4 個，最上面是 base_footprint
- 每個 link 都是 frame，沒形狀的也算。`base_footprint` = 車子在地上的位置。

### 實驗 C：撞牆 ✅ 猜對 B，自己說出「靠輪子轉動」
- RViz 只看里程計（輪子轉幾圈），輪子空轉 → 以為一直前進
- **機器人只知道感測器告訴它的事。**（📸 20）
- teleop：`i` 前進、`,` 後退、`j` 左轉、`l` 右轉、`k` 停

---

## 第 4 輪：感測器、gz_bridge、EKF（2026-12-05）✅

### 白話重點
| 步驟 | 檔案 | IMU 例子 |
|---|---|---|
| ① 裝在哪 | `.urdf` | `imu_link` + fixed joint |
| ② 規格 | `.gazebo` | `<sensor name="imu">`、50 Hz |
| ③ 接進 ROS | launch 的 bridge | `/imu@sensor_msgs/msg/Imu@gz.msgs.IMU` |

### 實驗 A：IMU 靜止 z ❌ 猜 -9.8 → 實際 +9.8（📸 17）
- 加速度計量「被推」，地面往上推。自由落體反而是 0。

### topic 清單（📸 18）
`/camera/*`、`/imu`、`/scan`、`/odom`（輪子）、`/odometry/filtered`（EKF）

### 實驗 B：為什麼註解掉 bridge 的 `/tf` 🤷 不知道 → 學到
- 兩台導航搶著報位置 → 只留 EKF
- `ros2 topic info /tf --verbose | grep -E "Node name|Endpoint type"` → 發的只有 ekf_filter_node、robot_state_publisher

### 實驗 C：追紅球 ✅ 猜對左邊（📸 21、22 錄影）
- `angular.z = 0.2 if cols/2 > cx else -0.2`：球在左 → 正的 → 左轉
- OpenCV 三步：挑紅色 → 找輪廓 → 算中心
- Gazebo 移動物體：按 T → 拖箭頭 → Esc
