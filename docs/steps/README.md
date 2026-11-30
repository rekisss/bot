# 詳細步驟：從零到雙臂跳舞

每一份都可以照著從頭重做一次：要打的指令、貼到哪裡、成功長什麼樣、我卡住的地方和解法。

| # | 主題 | 日期 | 過關成果 |
| --- | --- | --- | --- |
| 01 | [環境建置](01-環境建置.md) | 9/30 | WSL2 + Ubuntu 24.04 + ROS 2 Jazzy + Gazebo，用顯示卡畫圖 |
| 02 | [ROS 2 基礎（Week 1-2）](02-ROS2基礎-Week1-2.md) | 9/30 ～ 10 月初 | talker/listener、launch、remap、parameter、service |
| 03 | [URDF 與 Gazebo（Week 3-4）](03-URDF與Gazebo-Week3-4.md) | 10 月上旬 | 自己寫 URDF 小車，鍵盤在 Gazebo 開車 |
| 04 | [感測器（Week 5-6）](04-感測器-Week5-6.md) | 10/12 ～ 10/13 | 相機、影像壓縮、IMU + EKF、RGBD 點雲、OpenCV 追紅球 |
| 05 | [模擬手臂（Week 9-10）](05-模擬手臂-Week9-10.md) | 10/13 | 手臂組裝、ros2_control、摩擦力夾取、接觸感測器 |
| 06 | [逆運動學](06-逆運動學.md) | 10/14 ～ 10/15、11/30 | 修好 atan2 bug、可達性分析、兩桿 IK 選解與動畫 |
| 07 | [MoveIt 2](07-MoveIt.md) | 10/15 ～ 10/17 | Setup Assistant、moveit_py 走三點、障礙物、一鍵啟動 |
| 08 | [Pick & Place](08-pick-and-place.md) | 10/17 ～ 10/18 | 夾起紅色方塊放到指定位置，誤差約 1 cm |
| 09 | [自己的手臂 r005_arm](09-自己的手臂r005.md) | 10/13 ～ 10/19 | SolidWorks → URDF、關節極限、dance.py、Gazebo 雙臂 |

觀念整理看 [notes.md](../notes.md)，學習時間軸與反思看 [portfolio.md](../portfolio.md)，常用指令看[網站](https://rekisss.github.io/bot/)。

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
- 我電腦上 `~/ros2_ws/src` 裡的實際檔案還沒放上 GitHub；之後若程式和這裡不同，以電腦上的檔案為準。
