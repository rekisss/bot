# 06｜逆運動學 IK（2026-10-14 ～ 10-15，11-30 補做）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 05 模擬手臂](05-sim-arm.md) · [07 MoveIt 2 軌跡規劃 →](07-moveit.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：自己算「手尖要到這裡，每個關節要轉幾度」（逆運動學），修好 atan2 的 bug，學會判斷搆不搆得到。
> - **為什麼要做**：MoveIt 背後就是在解這種題目；自己算過一次，才看得懂它為什麼失敗。
> - **看不懂先複習**：[8 運動學](../basics.md#ch8)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件**：自己看懂並修好 IK 程式，手臂在 Gazebo 裡走到算出的位置；能判斷一個目標搆不搆得到。

- 正運動學 FK：關節角度 → 末端位置（一路乘下去）
- 逆運動學 IK：末端位置 → 關節角度（可能多解，也可能無解）

---

## A. MOGI Session 4：4 軸手臂的 IK（10/14 ～ 10/15）

檔案：`~/ros2_ws/src/Week-9-10-Simple-arm/bme_ros2_simple_arm_py/bme_ros2_simple_arm_py/test_inverse_kinematics.py`

手臂尺寸：上臂 `ua_link = 0.2`、前臂 `fa_link = 0.25`、夾爪 `tcp_link = 0.175`、肩膀高 `z_offset = 0.1`（單位 m）。

### 步驟 1：讀懂程式的 6 段

| 段 | 在做什麼 | 用到 |
| --- | --- | --- |
| ① | 設定桿長 | — |
| ② | 底座朝向 `j0` | `atan` / `atan2` |
| ③ | 從 TCP 退回手腕：扣掉夾爪 0.175（依夾爪角度拆成水平、垂直） | `cos`、`sin` |
| ④ | 把 3D 問題壓成 2D：水平距離 `r = sqrt(x² + y²)` | 畢氏定理 |
| ⑤ | 肩到手腕距離 `c`，用餘弦定理求肩角、肘角 | `asin`、`acos` |
| ⑥ | 腕角 `j3` 補償，讓夾爪維持指定角度 | 角度相加減 |

記法：**sin、cos：角度 → 分量；atan2、asin、acos：分量 → 角度。** IK 一路用第二組，FK 一路用第一組。

讀程式的小陷阱：`x = math.sqrt(y*y + x*x)` 這行之後，`x` 的意思變成水平距離 r，不再是 x 座標。

### 步驟 2：跑測試（不用開 Gazebo）

```bash
cd ~/ros2_ws/src/Week-9-10-Simple-arm/bme_ros2_simple_arm_py
python3 bme_ros2_simple_arm_py/test_inverse_kinematics.py
```

程式會把 IK 算出的角度丟回 FK，印出座標。印出來的座標 = 你給的目標，代表 IK 算對。

### 步驟 3：控制變因實驗（第 80 行改目標，其他不動）

```python
joint_angles = inverse_kinematics([-0.35, 0, 0.05], "closed", math.pi/2)   # 目標在背後
joint_angles = inverse_kinematics([0, 0.35, 0.05], "closed", math.pi/2)    # 目標在正側邊
```

每次跑之前**先猜**結果，再對照：

| 目標 | 結果 | 原因 |
| --- | --- | --- |
| (−0.35, 0, 0.05) 背後 | **安靜地算錯**，跑到 (0.35, −0.0, 0.05) | `atan(y/x)` 分不出前後，`sqrt` 又把負號平方掉 |
| (0, 0.35, 0.05) 側邊 | 報錯 | `y/x` 除以 0 |

「安靜地算錯」最危險：實機上手臂會很有自信地去錯的地方。

### 步驟 4：修 bug（第 22 行左右）

```python
j0 = math.atan(coords[1]/coords[0])     # 原本
j0 = math.atan2(coords[1], coords[0])   # 改成：中間的 / 換成逗號
```

`atan2(y, x)` 分別看 x、y 的正負號，回傳 −180° ～ 180° 的完整角度。改完重跑步驟 3，兩個都要對。

### 步驟 5：理解 `math domain error`

```
ValueError: math domain error
gamma = math.acos((ua_link*ua_link + c*c - fa_link*fa_link)/(2*c*ua_link))
```

`asin`、`acos` 的輸入只能在 −1 ～ 1。肩到手腕的距離 c 超過兩節手臂總長（0.2 + 0.25 = 0.45 m）時，括號裡會超出範圍，意思就是**手太短，搆不到**。

另一個發現：**夾爪角度會改變工作空間**。同一個點，夾爪水平時摸得到，朝下（`math.pi/2`）時手腕被抬高，可能就摸不到。

### 步驟 6：在 Gazebo 驗證

```bash
ros2 launch bme_ros2_simple_arm spawn_robot.launch.py              # 終端機 1
ros2 run bme_ros2_simple_arm_py inverse_kinematics                 # 終端機 2
```

手臂走到算出的位置。✅ **Session 4 過關（10/15）**

### 步驟 7：可達性分析（之後 pick & place 用到）

目標方塊在手臂座標 (0.50, 0, 0.02)，肩高 0.1：

| 夾法 | 手腕位置 | c | 結果 |
| --- | --- | --- | --- |
| 夾爪朝下 | 方塊正上方 0.175 | √(0.50² + 0.095²) ≈ 0.509 | ❌ > 0.45 |
| 夾爪水平 | 方塊後方 0.175 | √(0.325² + 0.08²) ≈ 0.335 | ✅ |

---

## B. 兩桿 IK 的 Python 驗證與選解（11/30）

完整程式、動畫和卡關紀錄在 [`ik/`](../../ik/)。

### 步驟 1：手算公式

```
c2 = (x² + y² − L1² − L2²) / (2·L1·L2)
q2 = ±acos(c2)                   ← 正負號 = 手肘朝哪邊（兩組解）
q1 = atan2(y, x) − atan2(L2·sin(q2), L1 + L2·cos(q2))
```

### 步驟 2：寫成 `ik_2link.py` 並驗證

```bash
cd ~/ros2_ws
python3 ik_2link.py
```

目標 (1, 1)、L1 = L2 = 1：兩組解 (0°, 90°)、(90°, −90°)，丟回 FK 都回到 (1.0, 1.0)。

| 目標 | 結果 |
| --- | --- |
| (2.5, 0)、(2, 1) | 距離 > 2，`unreachable`（正確） |
| (2, 0) | 手臂伸直，兩組解合成一組 |

### 步驟 3：`pick_closest` 選離目前姿勢最近的解

```python
def pick_closest(target, current):
    sols = [ik(*target, e) for e in (1, -1)]      # e 只能是 1 或 -1
    sols = [s for s in sols if s]
    return min(sols, key=lambda s: (s[0]-current[0])**2 + (s[1]-current[1])**2)
```

| current | 選到 | 備註 |
| --- | --- | --- |
| (0.2, 1.3) | (0, 1.571) | |
| (1.4, −1.3) | (1.571, −1.571) | |
| (0.8, 0.0) | (1.571, −1.571) | 3.11 對 3.06，幾乎平手 |
| (0.8, 0.5) | (0, 1.571) | 1.79 對 4.88 |

這就是 MoveIt 數值解的縮小版：從目前姿勢出發，只給最近的一組，手臂不會突然翻到另一邊。

### 步驟 4：做成動畫

```bash
sudo apt install python3-matplotlib python3-pil
python3 ik_full.py
explorer.exe .
```

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| 目標在背後卻跑到前面，沒報錯 | `atan` 分不出象限 | 改 `atan2` |
| `ZeroDivisionError` | x = 0 時 `y/x` | 改 `atan2` |
| `ValueError: math domain error` | 目標超出 0.45 m | 換搆得到的點或改夾爪角度 |
| 變數找不到、縮排錯 | 改程式時動到結構 | 對照原檔，一次只改一行 |
| `TypeError: ... 'ellipsis'` | `...` 沒填 | 換成算式 |
| `pick_closest` 選出怪數字 | 把 elbow 的 `(1, -1)` 改成 current | 改回 `(1, -1)` |
| 找不到 `ik_anim.py`、跑完沒 GIF | 在錯的資料夾，或檔案是舊內容 | `cd ~/ros2_ws`；`wc -l`、`tail` 確認後 `cat > 檔名 << 'EOF'` 重寫 |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 05 模擬手臂](05-sim-arm.md) · [07 MoveIt 2 軌跡規劃 →](07-moveit.md) · [指令網站](https://rekisss.github.io/bot/)
