# 機械手臂專題｜總操作手冊

> 🧭 [總操作手冊](guide.md) · [從零看懂](basics.md) · [詳細步驟 01–14](steps/) · [學習整理](notes.md) · [學習歷程](portfolio.md) · [口試問答](interview.md) · [專題論文](thesis.md) · [IK 練習](../ik/) · [指令網站](https://rekisss.github.io/bot/)

最後更新：2026-12-27

**這份是整個專題的入口。** 要做什麼都先看這裡：現在在哪一步、下一步點哪份文件、卡住怎麼辦、做完怎麼記錄。

> 📖 **觀念忘了、或完全沒基礎**：先看 [從零看懂](basics.md)。用生活比喻和圖解釋每個名詞，最後有名詞小字典和 21 題自我測驗。這份手冊只管「怎麼做」，那份管「為什麼」。

---

## 1. 現在在哪

| 項目 | 狀態 |
| --- | --- |
| 已完成 | 環境、ROS 2、URDF/Gazebo、感測器、教材手臂（ros2_control、IK、MoveIt、Pick & Place 誤差約 1 cm）、r005 雙臂在 Gazebo 跳舞、兩桿 IK 選解動畫、**r005 接 MoveIt（Python 下座標 ✅ 12/07、夾爪朝下 ✅ 12/21）**、**深度相機避障 OctoMap ✅ 12/21**、**物體辨識 A（顏色）✅ 12/21**、示教器自動連線（mirrored 下 ✅） |
| **剛過關** | 12/26：示教播放、臨時夾爪＋手腕鏡頭、手機遙控手臂（都已實測）→ [17](steps/17-auto-pick-phone.md)。之前：[12 物體辨識 A 段](steps/12-object-detection.md) ✅ 12/21、[11 避障](steps/11-octomap.md) ✅ 12/21 |
| **進行中** | [17 自動夾放](steps/17-auto-pick-phone.md)：自己找方塊、夾起來、放進盒子。第一版會半路掉；12/27 改成手腕鏡頭對準再夾，雲端 Gazebo 測過，**自己電腦還沒測** |
| **下一步** | ① 照 [17「明天從這裡開始」](steps/17-auto-pick-phone.md#明天從這裡開始) 實測自動夾放並錄影 ② 示教器 v7.2 燒錄、測辨識頁和控制頁 → 決定要不要合併 PR #7、`gripper-temp` ③ [12 B 段 YOLO](steps/12-object-detection.md#b換成-yolo) ④ OctoMap 手臂殘影：12/26 沒重現，再出現時照 [15 v7](steps/15-teach-pendant.md#v71222-凌晨進行中pr-7) 的方法查 |
| 之後 | 12 B YOLO → 13 夾力控制（模擬）→ 14 觸覺夾爪實機 + AI |
| 實體 | 手臂還沒開始；STM32 控舵機、PWM、計時器中斷已過（12/17～18）；**末端鏡頭 ESP32-S3 CAM 接上 ROS ✅（[16](steps/16-esp32-camera.md)，NAT 下 12.7 Hz）**；網路取捨 12/21 晚上解開：**留在 mirrored + 改用 Fast DDS**，大訊息就過得去（[16 第 6-0-1 節](steps/16-esp32-camera.md#6-0-1-改回-mirrored-之後1221-凌晨)）；示教器觸控 ✅ 12/21 修好 |

---

## 2. 全部路線

每一步都有「過關條件」：自己跑出來才算過，看懂不算。

| # | 階段 | 過關條件 | 狀態 |
| --- | --- | --- | --- |
| 01 | [環境建置](steps/01-setup.md) | WSL2 + ROS 2 Jazzy + Gazebo，用顯示卡畫圖 | ✅ |
| 02 | [ROS 2 基礎](steps/02-ros2-basics.md) | talker/listener、一個 launch 開兩個 node | ✅ |
| 03 | [URDF 與 Gazebo](steps/03-urdf-gazebo.md) | 自己寫的小車用鍵盤在 Gazebo 開 | ✅ |
| 04 | [感測器](steps/04-sensors.md) | 相機、IMU、RGBD 點雲、OpenCV 追紅球 | ✅ |
| 05 | [模擬手臂](steps/05-sim-arm.md) | 教材手臂在 Gazebo 動、會夾 | ✅ |
| 06 | [逆運動學](steps/06-inverse-kinematics.md) | 修好 atan2、可達性分析、兩桿 IK 選解 | ✅ |
| 07 | [MoveIt 2](steps/07-moveit.md) | Python 下座標，手臂繞過障礙物 | ✅ |
| 08 | [Pick & Place](steps/08-pick-and-place.md) | 夾起方塊放到指定位置 | ✅ |
| 09 | [自己的手臂 r005](steps/09-r005-arm.md) | SolidWorks → URDF → Gazebo 雙臂 | ✅ |
| 10 | [r005 接 MoveIt](steps/10-r005-moveit.md) | 用 Python 讓 r005 走到指定座標 | ✅（12/07）；加練姿態限制 ✅（12/21） |
| 11 | [深度相機避障](steps/11-octomap.md) | 放箱子擋路，手臂自己繞過（沒手動加障礙物） | ✅（12/21）|
| 12 | [物體辨識](steps/12-object-detection.md) | 鏡頭找到物體 → 算出 3D 座標 → 手臂走到正上方 | 🟡 A（顏色）✅ 12/21；B（YOLO）⬜ |
| 13 | [夾力控制（模擬）](steps/13-grip-force.md) | 夾力穩在設定值，加雜訊也不抖 | ⬜ |
| 14 | [觸覺夾爪實機 + AI](steps/14-tactile-learning.md) | 有觸覺 vs 無觸覺的成功率對照 | ⬜ |
| 15 | [示教器（延伸）](steps/15-teach-pendant.md) | 小螢幕顯示 3D 手臂，FK 驗證 0.00 mm；從螢幕叫 MoveIt 規劃 → 執行 | 🟡 顯示、MoveIt 規劃執行、自動連線完成（12/07）；12/21 重燒韌體、橋接改收壓縮影像；觸控 ✅（接線問題）、相機頁 ✅ 5 fps（Fast DDS）；點動／急停待做 |
| 16 | [末端鏡頭 ESP32-S3 CAM（延伸）](steps/16-esp32-camera.md) | 鏡頭 Wi-Fi 串流 → ROS topic，另一個程式收得到；Gazebo 裝分身鏡頭 | 🟡 A ✅（12/21，NAT 下 12.7 Hz）；mirrored 下影像過不了 DDS（待選方向）；B 分身 ⬜ |
| 17 | [自動夾放＋手機遙控（延伸）](steps/17-auto-pick-phone.md) | 按一次就把方塊全部放進盒子，盒子移走也找得到 | 🟡 夾爪、手機遙控 ✅ 12/26；自動夾放第二版待實測 |

**時間預估**（每週 6–10 小時）：10 約 1–2 週、11 約 1 週、12 約 2 週、13 約 1–2 週、14 約 6 週。

---

## 3. 每次做專題的固定流程

### 開工（3 分鐘）

> **懶人版：r005 控制台**（12/21 加的）：桌面雙擊「r005 控制台」→ 一個有按鈕的小視窗，按「清理」「Gazebo + MoveIt」「辨識」「手臂走過去」「收工同步」…，全部在**同一個終端機**（tmux）裡跑：**每個指令最多一頁**：已經開過的再按只會切過去（要重開：在那頁按 ↑ 再 Enter）；放方塊、走過去這類跑完就結束的，再按會在同一頁再跑一次。ESP32 鏡頭上線會自動開 node，示教器相機頁就有畫面。下面那排是分頁名稱，滑鼠點就能切換。第一次設定：
> ```bash
> cd ~/bot && git pull
> sudo apt install -y python3-tk fonts-noto-cjk tmux
> python3 ~/bot/tools/launcher.py --install      # 在桌面建捷徑，印 OK 就好
> ```
> 12/26 加的按鈕：隨機放方塊（清掉舊的／再多放／全部清掉，程式是 `tools/spawn_boxes.py`）、夾爪打開／合起來、手腕鏡頭畫面、有框的辨識畫面。這些要先裝好臨時夾爪（`gripper-temp` 分支）和 v7 辨識（`pendant-v7` 分支）才有反應。更新控制台：關掉視窗 → `cd ~/bot && git pull` → 重新雙擊捷徑。
>
> 示教器 v7.2 的「控制」頁也能按這些按鈕（控制台視窗要開著）：控制台每秒廣播自己的位址，示教器回傳按鈕名稱，名稱對應表是 `PENDANT_ACTIONS`。
>
> 手機遙控手臂（12/26）：`tools/phone_teleop.py`，iPhone 裝 HEBI Mobile I/O（免費，LeRobot 也用它），手機移到哪、手臂就移到哪；操作說明在程式最上面。只給模擬用，不會避障。
>
> 12/27 自動夾放修正：夾不穩、半路掉的原因是「還沒停穩就往下 → 指尖撞歪方塊 → 只夾到邊邊」，環境相機又被手擋住看不到。改成停在上方用手腕鏡頭對準再垂直往下（作者的想法）；另外改用模擬時間、方塊至少離底座 0.27 m。
>
> 自動夾放（12/26，第二版待實測，完整說明在 [17](steps/17-auto-pick-phone.md)）：先按「放藍色盒子／搬到別處」，再按「自動夾放 → 放進盒子」，程式是 `tools/pick_place.py`。相機每張畫面重新找紅方塊和藍色盒子，狀態機自己決定下一步，盒子途中移走也會跟著改目標；「指定位置」則是放到輸入的 x,y。靠顏色辨識、直接送關節命令（不經 MoveIt、不避障），只給模擬用。換 YOLO 時只改 `Vision.find()`。
>
> 關不掉 Gazebo（12/26 修好）：舊版「清理」會卡在 `~/clean.sh` 停 ros2 daemon。現在控制台直接砍；不開視窗也能清：`python3 ~/bot/tools/launcher.py --clean`。
>
> 新增按鈕：改 `tools/launcher.py` 的 `command_for()` 和 `gui()`。

0. 很久沒碰的話：先看那一步最上面的「💡 白話版」，不懂的詞點進從零看懂
1. 開「Ubuntu 24.04 LTS」（不是沒寫版本的 Ubuntu）
2. 打開這份手冊，看第 1 節「下一步」，點進那份步驟
3. 終端機：

```bash
conda deactivate 2>/dev/null                  # 有 conda 就先離開
pkill -9 -f "gz sim"                          # 清掉上次沒關乾淨的 Gazebo
cd ~/ros2_ws && source install/setup.bash     # 每個新分頁都要（寫進 .bashrc 就免）
```

### 做的時候

- 一次只做步驟文件裡的**一個小步驟**，做完對照「成功長什麼樣」再往下
- 指令只貼 `$` 右邊；`<link`、`def` 開頭的是檔案內容，不是指令
- 改了東西：

| 你改了 | 要 build 嗎 | 要重開 launch 嗎 |
| --- | --- | --- |
| 既有的 `.py`、`.urdf`、`.yaml` | 不用（有 `--symlink-install`） | 要 |
| 新增檔案、改 `setup.py` / `CMakeLists.txt` / `package.xml` | 要（`rb`） | 要 |

### 卡住（超過 30 分鐘就問）

1. 先查這三個地方（由近到遠）：
   - 那一步文件最下面的**卡關紀錄**
   - [指令網站](https://rekisss.github.io/bot/)的「卡住時」「開之前要注意」
   - 下面第 5 節「萬用急救」
2. 還是不行 → 在 Claude 的「專題」Project 裡貼：
   - 正在做哪一步（例如「10 的步驟 3」）
   - 跑的指令
   - 終端機最後 20 行（不要只截最後一行）
   - 相關檔案（`cat 檔名` 整份貼）

### 收工（5 分鐘）

```bash
# 跑 launch 的分頁按 Ctrl+C
pkill -9 -f "gz sim"
~/bot/tools/sync.sh "今天做了什麼"     # 把程式同步到 GitHub（第 4 節）
```

然後跟 Claude 說一句「今天做到 X 的步驟 Y」，它會更新進度看板。

---

## 4. 資料夾怎麼連在一起

```
電腦（WSL Ubuntu）
├── ~/ros2_ws/src/                 ← 程式真正在跑的地方
│   ├── Week-9-10-Simple-arm/      教材手臂（MoveIt、pick_place 都在這）
│   ├── r005_arm/                  自己的手臂
│   ├── （10 做）r005_moveit_config/  r005 的 MoveIt 設定
│   └── （10 做）r005_apps/           自己的應用程式（goto、辨識）
│
└── ~/bot/                         ← GitHub repo rekisss/bot（網站 + 文件 + 程式備份）
    ├── index.html                 指令網站 https://rekisss.github.io/bot/
    ├── docs/
    │   ├── guide.md               ★ 你現在看的這份（入口：怎麼做）
    │   ├── basics.md              ★ 複習觀念：比喻、圖、名詞字典、自我測驗
    │   ├── steps/01～14           每一步的詳細步驟 + 卡關紀錄
    │   ├── notes.md               觀念整理
    │   ├── portfolio.md           學習歷程（推甄）
    │   └── thesis.md              專題論文
    ├── ik/                        兩桿 IK 練習
    ├── ws/                        ← sync.sh 從 ~/ros2_ws 複製過來的自己的程式
    └── tools/sync.sh              一鍵同步 + 推上 GitHub

Claude「專題」Project
├── 專題操作手冊                    這份的副本，Claude 回答前會先讀
├── 專題進度看板                    現在位置、待辦、卡關紀錄
├── 機械手臂_ROS2學習手冊          觀念速查、常見坑
└── 學習歷程截圖步驟                推甄截圖
```

**誰連到誰**

- 每份文件最上面都有 🧭 導覽列，可以跳到手冊、上一步、下一步、網站
- 網站最上面「📘 專案地圖」可以點到每一份文件
- `ws/` 是電腦程式的備份，文件裡寫到的檔案都能在這裡找到

### 第一次設定 sync（只做一次）

```bash
sudo apt install -y git rsync gh
gh auth login                       # 選 GitHub.com → HTTPS → Login with a web browser
cd ~ && git clone https://github.com/rekisss/bot
chmod +x ~/bot/tools/sync.sh
~/bot/tools/sync.sh "第一次同步"
```

之後每次收工跑 `~/bot/tools/sync.sh "做了什麼"` 就好。它會：

1. `git pull`，先拿到 Claude 在雲端改的最新文件
2. 把 `~/ros2_ws/src` 裡自己的程式複製進 `~/bot/ws/`（不含 build、install、log）
3. commit + push，網站和 GitHub 一起更新

---

## 5. 萬用急救

| 症狀 | 先做這個 |
| --- | --- |
| `ros2: command not found` | 開到錯的 Ubuntu，或沒 source：`source /opt/ros/jazzy/setup.bash` |
| `Package 'xxx' not found` | `cd ~/ros2_ws && rb` |
| `No executable found` | `setup.py` 沒註冊或沒 build → `rb` |
| 改了沒反應、電腦很卡 | `pkill -9 -f "gz sim"` 後重開 |
| `waiting for service ...controller_manager` | 手臂在命名空間裡：加 `-c /arm_a/controller_manager` |
| 一堆殘留 node、整個怪怪的 | PowerShell：`wsl --shutdown`，重開 Ubuntu |
| Gazebo / RViz 黑畫面 | `gz sim --render-engine ogre`；確認 `echo $GALLIUM_DRIVER` 是 `d3d12` |
| MoveIt `Didn't receive robot state` | `ros2 param set /move_group use_sim_time true` |
| 貼上的東西亂掉 | 先 `Ctrl+C` 清空那一行，一次貼一行 |
| 某個終端機收不到別人收得到的 topic（`does not appear to be published`） | 那個終端機是改 `.bashrc` 之前開的（VS Code 的終端機要**整個 VS Code 關掉重開**）→ `echo $RMW_IMPLEMENTATION` 要是 `rmw_fastrtps_cpp` |
| rqt 下拉選單沒有 `.../compressed` | 用 `python3 ~/bot/tools/view_compressed.py`（控制台「看鏡頭畫面」） |
| MoveItPy 程式規劃失敗，`<octomap> - link1 ~ link6` 全撞 | 那支程式自己也建了 OctoMap、把手臂當障礙物 → launch 裡 `params.pop('sensors')`、`params.pop('camera_points')`（[12 卡關紀錄](steps/12-object-detection.md#卡關紀錄)） |
| 小 topic 有數字、影像或點雲 `hz` 沒數字（WSL mirrored） | 每個終端機都先 `unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER` + `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，全部重開（[11 實際做法第 0 節](steps/11-octomap.md#0-ddsmirrored-模式要用-fast-dds)） |
| `ros2 topic list` 卡住（連 `/rosout` 都沒有）、`ros2 daemon stop` 也卡住 | daemon 卡死：`pkill -9 -f _ros2_daemon`；指令加 `--no-daemon` |
| `ros2 run` 之後打的指令都沒反應 | `ros2 run` / `launch` / `topic hz` 會佔住視窗 → 另開一個終端機 |
| 一個 node 有在送，另一個視窗收不到 | 兩個視窗的 DDS 設定不一樣（`echo $RMW_IMPLEMENTATION` 比對）、daemon 是舊的、或大訊息傳不過去 → 先 `pkill -9 -f _ros2_daemon`，不行就 `wsl --shutdown` 全部重開，用原本的設定再測（[16 第 6 節](steps/16-esp32-camera.md#6-dds-環境為什麼另一個終端機一直收不到1221-解開)）。不要一邊改設定一邊測 |

---

## 6. 出問題後，步驟怎麼更新

每次卡關解掉，**解法要寫回文件**，下次才會更快。規則：

| 問題屬於 | 寫到哪 |
| --- | --- |
| 只在某一步發生 | 那一步文件最下面的「卡關紀錄」表格 |
| 每一步都可能遇到 | 本手冊第 5 節「萬用急救」＋網站「卡住時」 |
| 步驟本身寫錯（指令打錯、順序不對） | 直接改那一步的內文，並在卡關紀錄寫「已修正步驟 N」 |
| 推甄用得到的（自己想出解法的） | 另外記一行到 `portfolio.md` |

**怎麼改**（二選一）：

1. **跟 Claude 說**：「10 的步驟 3 卡在 xxx，用 yyy 解掉了，幫我更新」→ Claude 改文件、網站、進度看板，推上 GitHub；你在電腦跑 `sync.sh` 就會拉下來
2. **自己改**：GitHub 網頁點檔案 → 右上鉛筆 → 改完 Commit；或在 `~/bot` 改完跑 `sync.sh`

卡關紀錄的格式（照抄）：

```markdown
| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| 錯誤訊息關鍵字 | 為什麼 | 怎麼修（指令） |
```

---

## 7. 推甄產出對照

| 階段 | 要留的產出 | 放哪 |
| --- | --- | --- |
| 07–08 | MoveIt 規劃截圖、pick & place 錄影 | `portfolio.md` |
| 09 | SolidWorks ↔ Gazebo 並排圖 | `portfolio.md` |
| 10 | r005 走到指定座標的錄影 | `portfolio.md` |
| 11 | 放箱子、手臂繞過的前後對照 | `portfolio.md`、`thesis.md` 第 6 章 |
| 12 | 辨識框 + 夾取錄影 | 同上 |
| 13 | 夾力曲線圖（有無雜訊對照） | `thesis.md` |
| 14 | 有觸覺 vs 無觸覺成功率表 | `thesis.md`（**專題主成果**） |

截圖方法見 Project 裡的「學習歷程截圖步驟」。
