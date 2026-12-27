# CLAUDE.md

給 AI 助理（Claude Code / Claude 專題 Project）看的專案說明。**先讀完這份再動手。**

## 這是什麼

ROS 2 六軸機械手臂專題的「文件 + 網站 + 程式備份」repo，不是單純的程式庫。

- 網站：`index.html`（單檔，發佈在 https://rekisss.github.io/bot/ ）
- 文件：`docs/`（入口是 `docs/guide.md`）
- 程式備份：`ws/`（從作者電腦 `~/ros2_ws/src` 同步上來的副本）
- IK 練習：`ik/`

技術棧：ROS 2 Jazzy / Gazebo Harmonic / MoveIt 2 / WSL2 Ubuntu 24.04，手臂是用 SolidWorks 畫的 r005，全部先在模擬裡做。

## 讀者與語言

- 讀者是作者本人（高中生，推甄用），中文（台灣用語）。**所有文件、commit 訊息、回覆一律繁體中文**，技術名詞保留英文。
- 語氣：白話、直接、可照做。不要客套話，不要「讓我們開始吧」這種填充句。
- 每個步驟文件最上面都有「💡 白話版」和 🧭 導覽列，新增內容要沿用同樣格式。

## 最重要的一條規則：進度只有一處是真相

改了任何進度，**下面幾個地方要一起改，不能只改一處**：

| 檔案 | 要改什麼 |
| --- | --- |
| `docs/guide.md` 第 1 節「現在在哪」 | 已完成／進行中／下一步 |
| `docs/guide.md` 第 2 節路線表 | 那一步的狀態欄（✅ / 🟡 / ⬜） |
| `docs/steps/README.md` | 步驟總覽表、日期、過關成果 |
| `docs/steps/1X-*.md` | 該步驟正文加「進度」或「過關」註記 |
| `docs/portfolio.md` | 學習歷程時間軸 + 附錄截圖表（推甄要看這個） |
| `index.html` 的 JSON | 只有「指令或做法變了」才要動 |

卡關解掉一定要寫回文件：只在這一步發生的 → 該步驟的「卡關紀錄」表格；每步都可能遇到的 → `docs/guide.md` 第 5 節「萬用急救」。

## 檔案規則

- `ws/` 是備份，**不要當成原始碼改**。要改就改 `~/ros2_ws/src` 的版本，或直接改這裡並在回覆裡提醒「這要同步回電腦」。`ws/README.md` 已寫明。
- `docs/` 和 `index.html` 可以自由改，這是內容主體。
- 不要 commit `build/`、`install/`、`log/`、`__pycache__/`、`*.pyc`（已加 `.gitignore`）。
- 截圖放 `docs/screenshots/`，命名 `編號_階段或步驟_說明.png`（影片 `.mp4`），並補進 `portfolio.md` 的附錄表。
- 新增步驟文件要加進 `docs/steps/README.md` 的表，以及前後份的導覽列。

## index.html 的改法

所有卡片資料都在 `<script type="application/json" id="data">` 裡。一張卡片：

```json
{ "id": "c99", "where": "term", "title": "標題", "desc": "說明",
  "blocks": [{ "label": "終端機 1", "code": "ros2 launch ..." }], "note": "提醒" }
```

`where` 可填 `term`（Ubuntu 終端機）、`ps`（PowerShell）、`exp`（Windows 檔案總管）、`file`（VS Code）、`none`。改完務必確認 JSON 還合法（雙引號要 `\"` 跳脫）。

## 作者電腦上的指令（回答時可以直接引用）

```bash
rb                                            # = colcon build --symlink-install，自訂 alias
cd ~/ros2_ws && source install/setup.bash     # 每個新分頁
pkill -9 -f "gz sim"                          # 開工前清 Gazebo
~/bot/tools/sync.sh "今天做了什麼"            # 收工：sync 程式 + commit + push
~/clean.sh                                    # 清 gz sim、gz_ros2_control、move_group、rviz2、pendant_bridge
```

改檔案要不要 build：既有的 `.py/.urdf/.yaml` 不用（`--symlink-install`），新增檔案或改 `setup.py / CMakeLists.txt / package.xml` 要 `rb`。

## 目前位置（2026-12-27）

- 已完成 01–09、10（r005 接上 MoveIt，12/07 Python 下座標過關）、15 示教器的顯示與自動連線
- 10 的「加練：夾爪朝下（姿態限制）」✅ 12/21 對完答案：tool0 (0.299, 0.003, 0.278)、四元數 ≈ [1,0,0,0]、J2+J3+J5 = −3.159
- 11 深度相機避障 ✅ 12/21：自己的世界檔 `worlds/r005.sdf`（Sensors 外掛）、固定 RGBD 相機掛 `base_link`、`optical_frame_id` 用 `camera_link`、`sensors_3d.yaml` + `start_all` 加 octomap 參數
- **DDS：WSL 是 mirrored，所有終端機要 `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`**（並 unset `CYCLONEDDS_URI` 等）；CycloneDDS 在 mirrored 下大訊息（影像、點雲）過不去
- 12 物體辨識 A（顏色）✅ 12/21：`locate_object.py`（紅色 → 像素＋深度 → `camera_link_optical` → `base_link`）、`goto_target.py`（夾爪朝下到正上方 5 cm、失敗自動診斷）；（12/26 起環境相機改看正前方，方塊放離底座 0.27～0.38 m）；MoveItPy 的 launch 要拿掉 `sensors`、`camera_points` 參數
- 示教器 v7（PR #7、`pendant-v7` 分支）：3D／相機／儀表／任務／示教／辨識；儀表、任務、示教寫好，示教播放 ✅ 12/26（等 6 軸 < 2° 才走下一點）；v7.2 的辨識頁、控制頁寫好，燒錄後待確認
- 控制台 `tools/launcher.py`（tmux，每個指令最多一頁、鏡頭上線自動開 node）、`tools/view_compressed.py`
- 17 自動夾放＋手機遙控（12/26～27）：臨時夾爪＋手腕鏡頭在 `gripper-temp` 分支 ✅；`tools/phone_teleop.py`（HEBI）✅；`tools/pick_place.py` 第二版（手腕鏡頭對準再夾）放進盒子 ✅ 12/27 作者實測；`--aim` = 只對準不夾（示教器「走過去」用，待測），程式不經 MoveIt、不避障
- 下一步：12 B YOLO（B-1 安裝）→ 自動夾放錄影、示教器「走過去」確認 → 作者決定是否合併 PR #7、`gripper-temp` → 12 B 換 YOLO；OctoMap 手臂殘影 12/26 重開後沒重現，再出現再查
- 之後：13 夾力控制、14 觸覺夾爪實機 + AI。實體手臂還沒開始
- 延伸 16 末端鏡頭（2026-12-21 A 過關）：ESP32-S3 CAM（OV3660）→ `esp32_cam.py` → `/camera/image/compressed`，ESP32 的 IP 不固定（`.116`、`.114`），每次先查。**WSL 是 mirrored（示教器要）+ Fast DDS（`.bashrc`）**：鏡頭 `hz` 13.8 Hz、示教器相機頁 5 fps（12/21 晚上確認）。示教器重燒過韌體、橋接改收 `/camera/image/compressed`、觸控 12/21 修好（線沒接觸到＋排針順序）

## 已知的坑（回答前先想一下是不是同一個）

| 症狀 | 解法 |
| --- | --- |
| `waiting for service ...controller_manager` | 手臂在命名空間裡，加 `-c /arm_a/controller_manager`，或改用單臂 launch |
| 新增的 config 沒生效、RViz 手臂變白 | `CMakeLists.txt` 的 `install(DIRECTORY ...)` 沒含 `config/`，要重 build |
| `Didn't receive robot state ... time 300` | `move_group` 用真實時間 → `use_sim_time` 要寫死在 `start_all.launch.py` |
| `Action client not connected ... follow_joint_trajectory` | 程式太快（`time.sleep(2.0)`）或控制器根本沒起來（`ros2 action list \| grep follow`） |
| `exit code -11` 收尾 | MoveItPy 關閉的已知問題 → `rclpy.shutdown()` 前加 `robot.shutdown()` |
| Gazebo `D3D12: Removing Device` | WSL 與 Windows 顯示卡斷線 → PowerShell `wsl --shutdown` |
| `ros2 topic list` / `ros2 daemon stop` 卡住 | daemon 卡死 → `pkill -9 -f _ros2_daemon`，指令加 `--no-daemon` |
| 鏡頭 node 有送，另一個終端機收不到 | 殘留程式 / daemon / 視窗設定不一致 → 砍 daemon，不行就 `wsl --shutdown`，用原本的 CycloneDDS 重測（步驟 16 第 6-0 節） |
| MoveItPy 程式 `<octomap> - link1 ~ link6` 全撞 | 那支程式自己也建 OctoMap → launch 裡 pop `sensors`、`camera_points` |
| 小 topic 有數字、影像／點雲 `hz` 沒數字 | WSL mirrored + CycloneDDS 大訊息過不去 → 所有終端機改 Fast DDS（步驟 11 實際做法第 0 節） |
| 鏡頭 node `No route to host` | ESP32 IP 換了 → 序列埠看 IP，或 `ip neigh \| grep -i e0:72:a1` |
| 換控制器後 `START_STATE_IN_COLLISION` | SRDF 的 `disable_collisions` 是 0 → Setup Assistant 重跑 Self-Collisions |

完整清單在各步驟文件最下面的「卡關紀錄」和 `docs/notes.md`。

## 工作方式

- 一次只處理一個小步驟，不要一次改一大片文件。
- 回答裡要給「打什麼指令、貼到哪、成功長什麼樣」，不要只講概念。
- 不確定的名字（link、topic、controller）先叫作者跑查詢指令確認，不要硬猜。
- 改完程式要提醒作者哪個要 build、哪個要重開 launch。
- 回覆裡不要用 `*斜體*`、不要用 emoji（除非作者自己用）。
- 分支／PR：小改動直接提交到 `main`；較大改動開分支 + PR（repo 已有 PR #1、#2 的先例）。

## 相關文件索引

| 檔案 | 內容 |
| --- | --- |
| `docs/guide.md` | 入口：現在在哪、全部路線、開工收工流程、萬用急救 |
| `docs/basics.md` | 從零看懂：比喻、圖、名詞字典、21 題自我測驗 |
| `docs/steps/01–17` | 每一步的詳細步驟 + 卡關紀錄（16 是末端鏡頭，17 是自動夾放＋手機遙控） |
| `docs/notes.md` | 觀念筆記（ROS 2、URDF/TF、ros2_control、IK、MoveIt、CAD→URDF、除錯） |
| `docs/portfolio.md` | 學習歷程（推甄用），含截圖證據表 |
| `docs/thesis.md` | 專題論文期中草稿 |
| `ws/` | 電腦程式的備份，`ws/README.md` 有對照表 |
