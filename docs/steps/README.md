# 詳細步驟 01–17

> 🧭 [總操作手冊](../guide.md) · [從零看懂](../basics.md) · [學習整理](../notes.md) · [學習歷程](../portfolio.md) · [專題論文](../thesis.md) · [指令網站](https://rekisss.github.io/bot/)

每一份最上面都有「💡 白話版」說明這一步在做什麼、為什麼；看不懂的名詞點連結到[從零看懂](../basics.md)。

每一份都可以照著從頭重做一次：要打的指令、貼到哪裡、成功長什麼樣、我卡住的地方和解法。

| # | 主題 | 日期 | 過關成果 |
| --- | --- | --- | --- |
| 01 | [環境建置](01-setup.md) | 9/30 | WSL2 + Ubuntu 24.04 + ROS 2 Jazzy + Gazebo，用顯示卡畫圖 |
| 02 | [ROS 2 基礎（Week 1-2）](02-ros2-basics.md) | 9/30 ～ 10 月初 | talker/listener、launch、remap、parameter、service |
| 03 | [URDF 與 Gazebo（Week 3-4）](03-urdf-gazebo.md) | 10 月上旬 | 自己寫 URDF 小車，鍵盤在 Gazebo 開車 |
| 04 | [感測器（Week 5-6）](04-sensors.md) | 10/12 ～ 10/13 | 相機、影像壓縮、IMU + EKF、RGBD 點雲、OpenCV 追紅球 |
| 05 | [模擬手臂（Week 9-10）](05-sim-arm.md) | 10/13 | 手臂組裝、ros2_control、摩擦力夾取、接觸感測器 |
| 06 | [逆運動學](06-inverse-kinematics.md) | 10/14 ～ 10/15、11/30 | 修好 atan2 bug、可達性分析、兩桿 IK 選解與動畫 |
| 07 | [MoveIt 2](07-moveit.md) | 10/15 ～ 10/17 | Setup Assistant、moveit_py 走三點、障礙物、一鍵啟動 |
| 08 | [Pick & Place](08-pick-and-place.md) | 10/17 ～ 10/18 | 夾起紅色方塊放到指定位置，誤差約 1 cm |
| 09 | [自己的手臂 r005_arm](09-r005-arm.md) | 10/13 ～ 10/19 | SolidWorks → URDF、關節極限、dance.py、Gazebo 雙臂 |

**接下來（還沒做，照著做就好；做完補日期和卡關紀錄）**

| # | 主題 | 狀態 | 過關條件 |
| --- | --- | --- | --- |
| 10 | [r005_arm 接上 MoveIt](10-r005-moveit.md) | ✅ 12/05 ～ 12/07；加練夾爪朝下 ✅ 12/21 | Python 下座標 r005 走到 (0.3, 0, 0.4)；夾爪朝下：位置差 1～3 mm、姿態差約 1° |
| 11 | [深度相機避障（OctoMap）](11-octomap.md) | ✅ 12/21 | 固定深度相機 → 點雲 → OctoMap；中間放 40 cm 柱子，MoveIt 規劃自己繞過去（mirrored 下要用 Fast DDS） |
| 12 | [物體辨識（OpenCV → YOLO）](12-object-detection.md) | 🟡 A ✅ 12/21；B（YOLO）**下一步** | 紅方塊算出座標誤差 1.4～2.0 cm → 頂面法 0.25 cm，手臂夾爪朝下走到正上方 5 cm |
| 13 | [夾力控制（模擬）](13-grip-force.md) | ⬜ | 夾力穩在目標 ±10%，加雜訊不抖 |
| 14 | [觸覺夾爪實機 + 模仿學習](14-tactile-learning.md) | ⬜ | 有觸覺 vs 無觸覺的成功率表 |

**延伸（跟主線平行）**

| # | 主題 | 日期 | 成果 |
| --- | --- | --- | --- |
| 15 | [示教器：ESP32-S3 小螢幕 × ROS 2](15-teach-pendant.md) | 12/06 ～ 12/07 | 觸控螢幕顯示 3D 手臂、關節、末端座標、相機；FK 自我驗證 0.00 mm；可叫 MoveIt 規劃 → 確認 → 執行（待實測） |
| 16 | [末端鏡頭：ESP32-S3 CAM × ROS 2](16-esp32-camera.md) | 12/19 ～ 12/21 | OV3660 Wi-Fi 串流 → `esp32_cam.py` 自己切 JPEG → `/camera/image/compressed`，另一個終端機收到 12.7 Hz（平常的 CycloneDDS）✅；Gazebo 分身待做 |
| 17 | [自動夾放＋手機遙控](17-auto-pick-phone.md) | 12/26 ～ 進行中 | 臨時夾爪、手腕鏡頭、手機遙控 ✅；自動夾放第一版會掉，改用手腕鏡頭對準後放進盒子 ✅ 12/27 |

**從哪開始**：先看[總操作手冊](../guide.md)的「現在在哪」。觀念整理看 [notes.md](../notes.md)，學習時間軸與反思看 [portfolio.md](../portfolio.md)，常用指令看[網站](https://rekisss.github.io/bot/)。

---

## 每天的固定流程

**開工**

```bash
cd ~/ros2_ws && source install/setup.bash     # 每個新分頁都要（已寫進 .bashrc 就免）
conda deactivate                              # 有 conda 的話先離開
pkill -9 -f "gz sim"                          # 清掉上次沒關乾淨的 Gazebo
```

**改了東西之後**

| 你改了 | 要 build 嗎 | 要重開 launch 嗎 |
| --- | --- | --- |
| 既有的 `.py`、`.urdf`、`.yaml` | 不用（有 `--symlink-install`） | 要 |
| 新增檔案 | 要 | 要 |
| `setup.py`、`CMakeLists.txt`、`package.xml` | 要 | 要 |

**收工**

```bash
# 跑 launch 的分頁按 Ctrl+C，然後
pkill -9 -f "gz sim"
git add . && git commit -m "今天做了什麼"
```

整個 WSL 卡住：Windows PowerShell 跑 `wsl --shutdown`，再重開 Ubuntu。

## 問問題時要附

- 完整錯誤訊息（終端機最後 20 行，不要只截最後一行）
- 你跑的指令
- 相關的檔案（長檔案用 `cat` 整份印出來）

## 關於這些步驟

- 依當時的學習筆記、指令表和對話紀錄整理，日期以紀錄為準。
- 教材本身的程式（MOGI）以教材 repo 為準，這裡只放我自己寫或改過的部分。
- 我電腦上 `~/ros2_ws/src` 裡自己的程式，用 `tools/sync.sh` 複製到 [`ws/`](../../ws/)；若程式和這裡不同，以電腦上的檔案為準。
