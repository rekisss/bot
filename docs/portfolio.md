# 學習歷程｜從零開始的視覺力控機械手臂

> 🧭 [總操作手冊](guide.md) · [從零看懂](basics.md) · [詳細步驟 01–14](steps/) · [學習整理](notes.md) · [學習歷程](portfolio.md) · [專題論文](thesis.md) · [IK 練習](../ik/) · [指令網站](https://rekisss.github.io/bot/)

> 國立臺北科技大學 機電工程系 二年級
> 記錄期間：2026 年 9 月底 ～ 12 月 5 日（持續更新中）

---

## 一、動機

我想做的不是「會動的機械手臂」，而是**會感覺的機械手臂**。

工業手臂早就能精準地走到指定位置，但夾一顆雞蛋和夾一塊鐵，需要的力道完全不同。我希望手臂能用鏡頭看到東西在哪、自己規劃怎麼過去，再用壓力感測器決定該夾多緊。

一開始我對 ROS、模擬器、運動學都完全不熟，所以這份紀錄也是一份「從零開始」的學習歷程。

---

## 二、專題方向的演變

專題的方向不是一開始就定好的，而是邊學邊修正：

| 時間 | 方向 | 為什麼改 |
| --- | --- | --- |
| 10 月初 | 輸送帶上的零件分類（YOLO 辨識 + Jetson + Arduino） | 起點的構想 |
| 10 月初 | 改成「先做出實用的感測器 + AI 結合」，評估 LeRobot（SO-101）和 Isaac Lab | 輸送帶硬體成本高，而我最想學的是感測器 |
| 10 月中 | **確定架構**：移動交給現成工具（深度鏡頭 + MoveIt），只有「摸」的部分自己訓練 | 發現 MoveIt 是演算法、不用訓練；把精力集中在真正需要學習的力控 |

這個轉變讓我學到：**不是每個環節都要用 AI**。能用成熟演算法解決的（軌跡規劃、避障），就不需要訓練；真正沒有標準解的（夾力該多大），才值得投入訓練。

---

## 三、學習時間軸

### 第 1 階段：環境建置（9/30 前後）

在 Windows 上用 WSL2 裝好 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、MoveIt。

**遇到的困難**
- Microsoft Store 預設裝成 Ubuntu 26.04，ROS 2 Jazzy 不支援，要重裝 24.04
- 兩個 Ubuntu 並存，常常開錯視窗，出現 `ros2: command not found`
- Gazebo 很卡，發現 WSL2 預設用 CPU 算圖，加上 `GALLIUM_DRIVER=d3d12` 才改用顯示卡
- LeRobot 在 Windows 被 Smart App Control 擋下，我選擇不關閉安全功能，改裝在 WSL2

**收穫**：第一次理解 Windows、PowerShell、Linux 終端機是三個不同的世界，指令不能亂貼。

### 第 2 階段：ROS 2 基礎（MOGI Week 1-4）

跟著匈牙利 BME 大學的 MOGI-ROS 開源課程學 node、topic、launch、URDF、TF、Gazebo。

**產出**：自己寫出 talker / listener，看到兩支程式透過 topic 互傳訊息。

### 第 3 階段：感測器（MOGI Week 5-6，完成於 10/13）

在模擬小車上加相機、IMU、RGBD 深度相機，最後用 OpenCV 讓車子自動追紅球。

**印象最深的一刻**：車子卡在牆上時，Gazebo 裡車子停住了，RViz 裡車子卻繼續往前跑。這讓我真正理解「機器人只知道感測器告訴它的事」，也明白為什麼 IMU 要和其他感測器用 EKF 融合。

### 第 4 階段：模擬手臂（MOGI Week 9-10，10/13）

一天之內完成：組出 4 軸手臂 + 夾爪 → 接上 ros2_control 讓它真的會動 → 用摩擦力夾起方塊 → 在手指上加接觸感測器。

**遇到的困難**：手臂一直出不來，控制器連不上。最後發現是**舊的 Gazebo 沒關乾淨，在背景佔用 95% CPU**，新的手臂被生到舊世界裡。這個 bug 沒有任何錯誤訊息，是用 `ps aux` 一個一個查出來的。

**發現**：接觸感測器判斷「有沒有碰到」很可靠，但力的數值跳動很大。這對之後的力控很重要：模擬器給的力不能直接拿來當訓練資料。

### 第 5 階段：逆運動學（10/15）

自己推導 4 軸手臂的 IK：用 `atan2` 算底座方向，再用餘弦定理解兩連桿問題。

**我自己找到的 bug**：一開始用 `atan(y/x)`，目標在手臂側邊和背後時算錯。分析後發現 `atan` 分不出象限，改成 `atan2` 解決。

**也理解了 `math domain error`**：目標超出手臂長度時，餘弦定理會要求一個不存在的角度。這個錯誤其實是數學在告訴我「手太短」。

**11/30 補做：用 Python 驗證，並處理「多組解」**

- 把手算的兩桿 IK 寫成 `ik_2link.py`，用 FK 反驗證，兩組解都回到目標 (1, 1)。
- 寫 `pick_closest`：從兩組解裡選離目前姿勢最近的那組，理解 MoveIt 數值解為什麼跟起始姿勢有關。
- 做實驗發現：手臂接近伸直時兩組解幾乎等距，選擇會在兩邊之間翻。
- 用 matplotlib 做成動畫 GIF，看手臂從目前姿勢轉到選出的解。
- 自己犯的錯：把 `for e in (1, -1)` 裡的手肘方向誤改成 current 的數值；在錯的資料夾執行；檔案存成舊內容。學會用 `wc -l`、`tail` 確認檔案真的改到。

![IK 動畫](../ik/ik_full.gif)

程式和完整卡關紀錄：[`ik/`](../ik/)

### 第 6 階段：MoveIt 軌跡規劃（10/15 ～ 10/18）

| 日期 | 完成 |
| --- | --- |
| 10/15 | MoveIt Setup Assistant 產生設定，在 RViz 拖目標 → Plan → Execute |
| 10/16 | 用 Python（moveit_py）讓手臂依序走 3 個座標；加入障礙物，驗證 MoveIt 會拒絕穿過箱子 |
| 10/18 | **完成 pick & place**：夾起紅色方塊、放到指定位置，誤差約 1 cm |

**做 pick & place 前的關鍵判斷**：先用自己的 IK 算可達性，發現「夾爪朝下」手臂長度不夠（0.509 m > 0.45 m），只能「夾爪水平」從側面夾。所以最後的分工是：**我的 IK 決定夾爪朝向，MoveIt 負責避障路徑**。

原本排在 11 月初的進度，提早了將近三週完成。

### 第 7 階段：自己設計的手臂進入 ROS（10/13 ～ 10/19）

| 版本 | 狀況 |
| --- | --- |
| arm_description（SolidWorks 組合件 1） | 只有 3 個旋轉關節，**少了手肘**；總重估出 26 kg，Gazebo 會抬不起來 |
| **r005_arm**（6 軸） | 7 個零件、6 個關節，第一次在 RViz 看到自己畫的手臂 |

在 RViz 拉滑桿時發現 joint1、2、4、5 拉到極限會撞到，於是自己逐一找出每個關節真正不會撞到的範圍，取代匯出工具填的暫定值。最後寫了 `dance.py`，用正弦函數讓 6 個關節自己擺動。

**學到**：關節極限要同時考慮「零件會不會撞」和「馬達能轉多少」，取比較嚴格的那個。

---

### 第 8 階段：隔一個多月回頭複習（12/04 ～ 12/05）

做到第 7 階段後我發現：學得很快，但也忘得很快。所以我用「**先猜 → 再跑 → 考自己**」的方式，拿自己以前寫的程式重新複習 ROS 2 基礎到 MoveIt，分 5 輪（紀錄在 Claude 專題的「ROS2複習紀錄」）。

**誠實的成績**
- 第 1 輪測驗只答對 **1/5**；隔天重考同樣的觀念（換成手臂的情境），那 4 題**全對**
- 猜錯最多次的是「看不到的 link 也算」：`base_footprint`、`world`、`tool0` 我都漏數過，最後整理出規律 **joint 數 = link 數 − 1**
- 手算 IK 時發現自己一直把 `acos` 讀成「a × cos」，其實是反餘弦（給 cos 值、求角度）

**複習時順便抓到的舊 bug**
- `publisher_param.launch.py` 放在 `launch/` 外面，從來沒被 install，一直跑不起來
- RViz 開小車卻出現手臂：前一天留下的 `robot_state_publisher` 沒關，還在發手臂的 URDF
- **r005 整支倒在地上**（[23](<screenshots/23_卡關_r005雙臂沒有ros2_control倒地.png>)、[24](<screenshots/24_卡關_r005倒地特寫.png>)）：URDF 根本沒有 `<ros2_control>`，關節沒有馬達撐；底座也沒有鎖在 `world` 上。加上 `world` 固定點和 `<ros2_control>` 後站起來了（[25](<screenshots/25_階段8_r005站起來_Gazebo與RViz.png>)）

**學到**：「能跑」不代表設定是對的，有時候只是剛好有舊的東西撐著。

### 第 9 階段：r005 接上 MoveIt（12/05）

讓自己的 6 軸手臂也能用 MoveIt 規劃路線：

1. 在 `link6` 後面加 `tool0`（手尖）。第一次從 SolidWorks 量到 16 mm，但從 STL 驗算是 12.5 mm，回頭確認才發現我量的起點不是 link6 的座標原點。**一個點的位置一定要講「相對於誰」**
2. 控制器從 ForwardCommandController 換成 **JointTrajectoryController**：MoveIt 送的是「一整條帶時間的路線」，舊控制器只聽得懂「6 個角度」
3. MoveIt Setup Assistant 產生 `r005_moveit_config`
4. RViz 規劃 `ready` ↔ `home`，Gazebo 的手臂跟著走（[45](<screenshots/45_步驟10_r005_MoveIt走到ready_RViz與Gazebo.png>)、[46](<screenshots/46_步驟10_r005_MoveIt走回home.png>)、[47 錄影](<screenshots/47_步驟10_r005_MoveIt規劃執行_錄影.mp4>)）

**遇到的困難（每個都是讀 log 找到原因）**

| 現象 | 原因 | 解法 |
| --- | --- | --- |
| 換控制器後 RViz 手臂變白 | CMakeLists 沒 install `config/` | 加上 `config` 重新 build |
| `START_STATE_IN_COLLISION` | Setup Assistant 沒產生碰撞表，相鄰零件被當成撞在一起 | 編輯重跑，只產生 SRDF |
| 規劃成功但找不到控制器 | 精靈產生的 `moveit_controllers.yaml` joints 是空的 | 手動填 joint1～6 |
| `ABORTED: deviates … joint1` | Plan 時手臂還在動，起點過時 | 放寬起點容許度 |
| `CONTROL_FAILED: timed out`，但控制器其實走完了 | Gazebo 只跑到真實時間的 63%，MoveIt 等不及 | 加大執行時間倍率 |
| `Didn't receive robot state` | move_group 重開後 `use_sim_time` 變回 False | 做一鍵 `start_all.launch.py`，把時鐘設定寫死 |

**學到**：一句 `fail` 看不出原因。把 log 存下來（`tee`）、照時間戳排出來，就能分辨是「規劃」還是「執行」出錯。例如 `CONTROL_FAILED` 那次，時間戳顯示 MoveIt 等了 5.1 秒就放棄，控制器其實在 6.85 秒時走完了。

---

## 四、反思：我是不是太依賴 AI？

10/18 完成 pick & place 之後，我發現自己雖然「會跑」，但不一定「會寫」，也不一定「會修」。誠實盤點：

| 部分 | 誰做的 |
| --- | --- |
| 找出 `atan` 的 bug、推導並手算驗證 IK | 我 |
| 修縮排、變數範圍、參數傳遞的錯誤 | 我（AI 給提示） |
| `pick_place.py`、launch 檔、設定檔的初版 | 大部分是 AI 寫、我貼上 |
| 除錯時判斷問題在哪 | 大部分是 AI 判斷、我執行 |

所以我和 AI 訂了新的合作規則：

- AI 只給**規格和提示**，程式我自己寫
- 出錯時先由**我猜**原因，猜完才看答案
- 用**自己的話**講一遍，講得出來才算懂
- 一次只走一小步

這樣會慢很多，但從那之後寫 `dance.py` 時，填振幅、判斷不能超過 limit、預測兩個 node 同時發訊息會怎樣，都是我自己想的。我覺得這才是真正的學習。

---

## 五、能力成長對照

| 能力 | 9 月底 | 10 月 19 日 |
| --- | --- | --- |
| Linux 終端機 | 分不清 PowerShell 和 Ubuntu | 會用 `grep`、`sed`、`ps`、管線過濾輸出 |
| ROS 2 | 沒聽過 node | 能說明 node / topic / service / launch 的分工，自己寫 publisher |
| 機器人建模 | 只會畫 CAD | 能讀寫 URDF，理解 link、joint、TF、慣量 |
| 運動學 | 只學過靜力學 | 能推導 4 軸手臂 IK，做可達性分析 |
| 軌跡規劃 | 無 | 能用 MoveIt 加障礙物、用 Python 下目標、完成 pick & place |
| 除錯 | 看到紅字就慌 | 會分段定位（Gazebo 有 / ROS 沒有）、看時間戳、查背景程式 |

---

## 六、接下來的目標

1. ~~讓 r005_arm 進入 Gazebo，重跑 6 軸版的 MoveIt 設定~~ ✅ 12/05 完成；下一步用 Python 下座標讓 r005 走過去
2. 深度相機 + OctoMap：手臂自己看到障礙物並繞開
3. YOLO 辨識物體，把像素座標轉成手臂座標
4. **力控**：接觸感測器 + PID 讓夾力穩定在設定值，加雜訊也不抖
5. 實機：採購馬達與感測器、校正，做「有壓力感測 vs 沒有壓力感測」的對照實驗

---

## 附錄：截圖證據

全部截圖在 [`screenshots/`](screenshots/)，照階段排列：

| 階段 | 截圖 | 證明什麼 |
| --- | --- | --- |
| 1 ROS 2 核心 | [12 topic 發送與接收](<screenshots/12_階段1_topic發送與接收.png>) | launch 一次開兩個 node，用 remap 把 topic 改名，再用 echo 驗證 |
| 2 ROS 2 進階 | [13 service 呼叫](<screenshots/13_階段2_service呼叫成功.png>) | client 先開會一直等 server 上線，接通後算出 3 + 5 = 8 |
| 3 URDF | [14 輪子關節滑桿](<screenshots/14_階段3_URDF輪子關節滑桿.png>) | 小車兩個 continuous 關節，用滑桿手動轉 |
| 3 模擬 | [01 Gazebo 世界](<screenshots/01_階段3_Gazebo世界與機器人.png>)、[04 手臂夾取場景](<screenshots/04_階段3_Gazebo手臂夾取場景.png>)、[20 磚牆世界](<screenshots/20_階段3_Gazebo小車_磚牆世界.png>) | 機器人進到物理模擬；撞牆時 Gazebo 卡住、RViz 繼續跑（里程計只看輪子） |
| 3 TF | [05 手臂座標軸](<screenshots/05_階段3_手臂TF座標軸.png>) | 每個 link 的座標系 |
| 4 MoveIt | [06 規劃介面](<screenshots/06_階段4_MoveIt規劃介面.png>)、[07 互動標記](<screenshots/07_階段4_手臂與互動標記.png>)、[15 桌面夾取場景](<screenshots/15_階段4_Gazebo手臂桌面夾取場景.png>) | MoveIt 拖目標、pick & place 的場景 |
| 5 感測器 | [17 IMU 靜止讀值](<screenshots/17_階段5_IMU靜止讀值z9.8.png>)、[18 感測器 topic 清單](<screenshots/18_階段5_感測器topic清單.png>)、[19 房屋世界](<screenshots/19_階段5_Gazebo感測器小車_房屋世界.png>) | 靜止時加速度計 z = +9.8（地面往上推）；相機、IMU、LiDAR、EKF 的 topic 都接進 ROS |
| 5 OpenCV | [21 追紅球](<screenshots/21_階段5_OpenCV追紅球.png>)、[22 錄影](<screenshots/22_階段5_OpenCV追紅球_錄影.mp4>) | 挑紅色 → 找輪廓 → 算中心 → 依位置左右轉追球；拖動紅球，車子會轉頭追 |
| 5 深度相機 | [02 相機與點雲](<screenshots/02_階段5_RViz相機影像與點雲.png>)、[03 點雲掃出房間](<screenshots/03_階段5_RViz點雲掃出房間.png>)、[11 感測器顯示設定](<screenshots/11_RViz感測器顯示設定.png>) | RGBD 相機資料進到 RViz |
| 8 自己的手臂 | [10 r005 模型](<screenshots/10_階段8_自己的手臂模型.png>) | SolidWorks 轉出的 URDF 在 RViz 顯示 |
| 8 CAD 原圖 | [35 SolidWorks 組合圖](<screenshots/35_階段8_r005_SolidWorks組合圖.png>) | 自己畫的 R005 六軸手臂；和 25 號並排 = CAD → URDF → 模擬 |
| 8 程式與建置 | [36 colcon build 成功](<screenshots/36_程式_colcon_build成功.png>)、[37 套件結構](<screenshots/37_程式_r005套件結構.png>)、[38 one_arm.launch.py](<screenshots/38_程式_one_arm_launch.png>)、[39 controllers.yaml](<screenshots/39_程式_controllers_yaml.png>)、[40 URDF world + ros2_control](<screenshots/40_程式_URDF_world與ros2_control.png>) | 自己的 r005 套件：單臂 launch、ros2_control 設定、把底座鎖在 world 上 |
| 8 卡關：r005 倒地 | [23 雙臂倒地](<screenshots/23_卡關_r005雙臂沒有ros2_control倒地.png>)、[24 倒地特寫](<screenshots/24_卡關_r005倒地特寫.png>) | URDF 沒有 `<ros2_control>`（關節沒馬達撐）+ 底座沒鎖在 `world` 上 → 整支躺平 |
| 8 解法：r005 站起來 | [25 Gazebo 與 RViz](<screenshots/25_階段8_r005站起來_Gazebo與RViz.png>)、[26 node / 控制器 / 關節介面](<screenshots/26_階段8_r005_node_控制器_關節介面.png>) | 加 `world` 固定點 + `<ros2_control>` + `gz_ros2_control` 外掛，改成單臂 `one_arm.launch.py` → 兩個控制器 active，6 個 command interface |
| 8 下指令 | [27 手臂彎下來](<screenshots/27_階段8_r005下指令後彎下來.png>)、[28 joint_states 儀表板](<screenshots/28_階段8_joint_states儀表板.png>) | 發 6 個角度手臂就動；只給 5 個會被整包拒絕（看儀表板驗證，不靠眼睛猜） |
| 4 MoveIt 規劃執行 | [31 拖目標](<screenshots/31_階段4_MoveIt拖目標與規劃.png>)、[32 Executed](<screenshots/32_階段4_MoveIt規劃執行成功_Executed.png>)、[33 錄影](<screenshots/33_階段4_MoveIt規劃執行_錄影.mp4>)、[34 執行後 RViz 與 Gazebo 一致](<screenshots/34_階段4_MoveIt執行後_RViz與Gazebo一致.png>) | 拖目標 → Plan → Execute，兩次都成功；KDL 數值解從目前姿勢出發，選最近的解（跟自己寫的 pick_closest 同一個想法） |
| 步驟 10 卡關：換控制器 | [41 RViz 變白](<screenshots/41_卡關_r005換控制器後RViz變白.png>)、[42 controller_manager 等不到](<screenshots/42_卡關_config沒install_controller_manager等不到.png>) | 新增 `controllers_moveit.yaml` 後手臂變白：CMakeLists 沒 install `config/`，新檔沒被裝進 `install/`（舊檔是以前 build 留下的） |
| 步驟 10 解法 | [43 CMakeLists 加 config](<screenshots/43_解法_CMakeLists加上config.png>)、[44 JointTrajectoryController active](<screenshots/44_解法_JointTrajectoryController_active.png>) | 加上 `config` 重新 build → arm_controller 變成 JointTrajectoryController（MoveIt 能接的那種） |
| 步驟 10 ✅ r005 接上 MoveIt | [45 走到 ready](<screenshots/45_步驟10_r005_MoveIt走到ready_RViz與Gazebo.png>)、[46 走回 home](<screenshots/46_步驟10_r005_MoveIt走回home.png>)、[47 錄影](<screenshots/47_步驟10_r005_MoveIt規劃執行_錄影.mp4>) | 自己的 6 軸手臂：MoveIt 規劃 → JointTrajectoryController 執行 → Gazebo 跟著走 |
| IK 手算 | [29 c2 與 q2](<screenshots/29_IK手算_c2與q2.jpg>)、[30 q1 與 FK 驗算](<screenshots/30_IK手算_q1與FK驗算.jpg>) | 兩桿手臂到 (1, 1)：c2 = 0 → q2 = ±90°、q1 = 0°，FK 驗算回到 (1, 1)；過程中抓到「acos 是反餘弦不是 a × cos」的誤解 |
| 卡關 | [08 Fixed Frame 錯誤](<screenshots/08_卡關_FixedFrame_map不存在.png>)、[09 Description Topic](<screenshots/09_卡關_DescriptionTopic設定.png>) → [16 修好後](<screenshots/16_卡關修好後_RViz狀態OK.png>) | 錯誤 → 原因 → 解法 |

r005_arm 的程式在 [`ws/r005_arm/`](../ws/r005_arm/)。

---

## 附錄：相關檔案

- [詳細步驟（每個階段怎麼重做）](steps/)
- [學習整理（觀念筆記）](notes.md)
- [專題論文（進行中）](thesis.md)
- [指令與程式架構複習網站](https://rekisss.github.io/bot/)
