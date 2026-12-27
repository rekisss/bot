# 學習歷程｜從零開始的視覺力控機械手臂

> 🧭 [總操作手冊](guide.md) · [從零看懂](basics.md) · [詳細步驟 01–14](steps/) · [學習整理](notes.md) · [學習歷程](portfolio.md) · [專題論文](thesis.md) · [IK 練習](../ik/) · [指令網站](https://rekisss.github.io/bot/)

> 國立臺北科技大學 機電工程系 二年級
> 記錄期間：2026 年 9 月底 ～ 12 月 7 日（持續更新中）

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

#### 9-1 加練：夾爪朝下，先算再跑（12/07 算、12/21 對答案）

只給位置的話，手腕轉成什麼角度都算「到了」。加上「tool0 的 z 軸朝正下方」的姿態限制，**寫程式之前先自己算三個答案**：

| 題目 | 自己算的 | Gazebo 實際 |
| --- | --- | --- |
| 朝下的四元數（繞 x 轉 180°，q = [u·sin(θ/2), cos(θ/2)]） | [1, 0, 0, 0] | [1.000, −0.005, −0.009, −0.007] |
| 夾爪朝下時目標最高多少（手腕在目標上方 0.138 m、大小臂 0.433 m） | z ≤ 0.341，取 0.28 | 走到 (0.299, 0.003, 0.278) |
| J2 + J3 + J5（三個平行軸，轉角相加） | ±π ≈ ±3.14 | −3.159 |

12/08 規劃成功但 Gazebo 因 GPU 斷線沒跑，隔了兩週才對答案。三個都對到，誤差也都解釋得出來：姿態限制容許 0.02 rad（約 1.15°），實際偏差 0.6°～1.0°；而 **J2+J3+J5 差 π 的 1.0°，剛好等於 pitch 的 1.003°**，兩個量互相驗證，表示「平行軸轉角相加」這個想法是對的。

### 第 10 階段：示教器（12/06 ～ 12/07）

**為什麼做**：r005 接上 MoveIt 之後，手臂都在電腦螢幕裡動。工廠裡的手臂旁邊都有一台「示教器（teach pendant）」：拿在手上，看得到手臂狀態，能點動、能急停。我想自己做一台縮小版：ESP32-S3 + 4 吋觸控螢幕，用 Wi-Fi 接 ROS 2。它跟主線（10–14）平行，但用到的 **FK、座標轉換、MoveIt action** 全都是主線的觀念，等於換個方式再練一次。

完整做法與接線在 [步驟 15](steps/15-teach-pendant.md)，每支腳的用途整理成 [ESP32-S3 腳位圖解](https://rekisss.github.io/bot/docs/esp32-pinout.html)，程式在 [`ws/pendant/`](../ws/pendant/)。

#### 10-1 硬體：買料、接線、讓螢幕亮

1. **買料**：ESP32-S3-N16R8（16 MB Flash + 8 MB PSRAM，畫 3D 要大記憶體）、4 吋 ST7796S SPI 觸控螢幕（XPT2046 電阻式觸控）、麵包板、杜邦線。Wi-Fi 鏡頭先不買，之後用 Gazebo 的虛擬相機
2. **接線**（[48](<screenshots/48_示教器_接線_ESP32與ST7796.jpg>)、[49](<screenshots/49_示教器_接線_觸控改走SPI3.jpg>)）：螢幕走 SPI2（SCK 12、MOSI 11、DC 8、CS 10、RST 9），觸控**獨立走 SPI3**（15/16/17/18）
3. 用 LovyanGFX 驅動，螢幕 27 MHz；中文字用 efontTW 字型

**遇到的困難**

| 現象 | 原因 | 解法 | 學到 |
| --- | --- | --- | --- |
| 上傳後一直 `waiting for download` | 一條長紅線碰到 **GPIO0**，開機時被拉低 → 進下載模式 | 避開 strapping pin（0/3/45/46） | 有些腳位**開機那一瞬間**的電位會決定晶片做什麼，不能隨便接 |
| 觸控完全沒反應（`n=0`、IRQ 卡 0） | 螢幕的 SDO 和觸控共用 MISO，互相干擾 | 觸控改走另一組 SPI（SPI3），螢幕 SDO 不接 | 共用匯流排要確定每個裝置不用時會「放手」 |
| N16R8 有些腳不能用 | 8 MB PSRAM 是 octal 模式，佔掉 GPIO 35/36/37 | 接線表避開 | 同一顆晶片不同型號，可用腳位不同，要看型號 |
| 第一次校正點錯 | 第 2 個點重複按到 | 重校正，加「開機按住螢幕 = 重新校正」 | 校正值存起來前要先驗證合不合理（四角應該拉開） |
| `'LGFX' does not name a type`、`expected '}'` | 從聊天複製程式只貼了一半 | 一律用完整檔案 / 複製鍵 | 編譯錯誤的**第一行**通常才是真正原因 |
| 程式 117% 太大放不下 | 中文字型很肥 | Partition Scheme 改 3 MB APP | Flash 是分區的，App 區可以調大 |
| 畫面一直閃 | 先以為是刷新太慢（改 sprite、改分段畫都還在閃）→ 最後發現是 **Wi-Fi 省電模式**一醒一睡，3.3 V 掉電 | `WiFi.setSleep(false)` + 降發射功率 | 軟體看起來的問題，根因可能在**電源**。要一次只改一個變因 |

最後校正值：`235, 3931, 213, 250, 3854, 3956, 3865, 222`。

#### 10-2 通訊：為什麼用 Wi-Fi，不用 USB

ROS 2 跑在 WSL2 裡，WSL2 要碰 USB 序列埠很麻煩（要 usbipd），而且示教器本來就該是無線的。所以設計成：

| 通道 | 送什麼 | 為什麼選它 |
| --- | --- | --- |
| UDP 5005 | 關節角、各 link 位姿、極限、末端座標、規劃狀態（小、每秒 15–20 次） | 掉一包沒關係，下一包馬上來；不要等重傳 |
| TCP 5006 | 3D 網格、相機 JPEG（大、只送一次或偶爾） | 少一個 byte 整個模型就壞掉，一定要可靠 |
| UDP 回傳 | 示教器 → 電腦：目標點、執行、取消 | ESP32 回給「剛剛送封包來的那個位址」，不用寫死電腦 IP |

電腦端是一個 ROS 2 node `pendant_bridge.py`：訂閱 `/joint_states`、查 TF、讀 URDF 的 STL，翻譯成小封包丟給 ESP32。

**卡關**：v4 螢幕一片黑 → 看 bridge 的 log，`ESP_IP` 寫成 `192.168.119`（少一段）。**先看 log 再懷疑程式**。

#### 10-3 3D 顯示的演進（這段最好玩，也最多數學）

| 版本 | 做法 | 結果 / 問題 |
| --- | --- | --- |
| v1 點雲 | 把 STL 的頂點投影到螢幕上，畫成點（[51](<screenshots/51_示教器_第一版點雲_糊成一塊.jpg>)） | **糊成一塊**，前後分不清 |
| v2 點雲改良 | 加法向量判斷正反面、深度遮擋、邊緣點，切換不同顯示模式（[52](<screenshots/52_示教器_點雲改良_模式1.jpg>)–[55](<screenshots/55_示教器_點雲改良_模式4.jpg>)） | 好一點，但我自己看「三個都不太清楚」 |
| v3 三角面 | 改畫**實心三角形** + 光照 + 由遠畫到近 + 自動縮放（[56 電腦模擬預覽](<screenshots/56_示教器_v4三角面渲染_電腦模擬預覽.png>)） | 第一次真的像手臂 |
| v4–v5 完整版 | 顏色分 link（橘 / 灰）、地面陰影、末端 XYZ 軸、接近極限變紅、選中的關節變青、MoveIt 規劃的「幽靈手臂」、平滑著色 | 「很不錯了」 |

每一步用到的觀念：

| 觀念 | 用在哪 | 一句話 |
| --- | --- | --- |
| 四元數旋轉 | TF 給的是 (x, y, z, qx, qy, qz, qw) | 把 STL 的點從 link 座標轉到世界座標：p' = R·p + t |
| 透視投影 | 3D → 2D 螢幕 | 除以深度：越遠越小 |
| 軌道相機 | 手指拖曳旋轉 | 改 yaw / pitch，相機繞著手臂轉 |
| 背面剔除 | 少畫一半三角形 | 法向量和「看過去的方向」內積 > 0 就是背面 |
| Lambert 光照 | 面的明暗 | 亮度 = 法向量 · 光的方向 = cos θ |
| 外積求法向量 | 每個三角形 | 兩條邊外積 = 垂直於面的向量 |
| 畫家演算法 | 誰擋住誰 | 照深度排序，由遠畫到近（ESP32 記憶體不夠做完整 Z-buffer） |
| 正投影陰影 | 地面陰影 | 把每個點的 z 壓成 0 |
| 網格簡化 | 每個 link 只留約 450 個三角形 | 頂點分格合併（vertex clustering），ESP32 才畫得動 |
| Gouraud 平滑著色 | 不要一格一格的面 | 每個頂點算亮度，三角形內部內插 |

**抓到的 bug**：電腦模擬預覽時發現底座一直是青色 → 「沒選關節」是 `-1`，底座的關節編號也是 `-1`，`-1 == -1` 成立。改成 `j >= 0 && j == selJoint`。**用預覽圖先驗證，再燒到板子上**，省很多次上傳。

#### 10-4 正運動學自我驗證：FK 誤差 0.00 mm

bridge 裡自己寫了一個 `Chain` 類別：從 URDF 讀每個 joint 的 origin（xyz + rpy）和轉軸，用 **Rodrigues 公式**算轉動矩陣，一節一節乘 4×4 齊次矩陣，算出 world → tool0。開機 3 秒後和 TF 的結果比對，log 顯示 **0.00 mm**。

這代表我寫的 FK 和 ROS 的 robot_state_publisher 算出來一模一樣。之後 MoveIt 規劃出來的關節角，就能自己用 FK 算出整條路徑畫在螢幕上，不用再問 TF。

#### 10-5 從示教器叫 MoveIt：規劃 → 確認 → 執行

新增「移動」頁：用 X± / Y± / Z± 按鈕移動目標點（步距 5 mm / 1 cm / 5 cm 可切），停手 0.4 秒後 bridge 自動送給 MoveIt **只規劃不執行**（`plan_only`），螢幕上出現半透明的幽靈手臂和末端路徑；確認沒問題按「執行」才真的動。

| 設計 | 為什麼 |
| --- | --- |
| 先 plan、要按才 execute | 跟 RViz 一樣：**先看再動**，示教器上的誤觸不能直接讓手臂動 |
| 保持末端姿態（容許 0.3 rad），失敗就自動放寬再試一次 | 只動位置時，盡量不要讓夾爪亂轉 |
| 按下執行時，如果手臂已經偏離規劃起點 > 0.05 rad 就拒絕 | 起點過時的軌跡很危險（第 9 階段 `ABORTED: deviates` 就是這個） |
| 一份規劃只能執行一次；取消時用序號丟掉晚到的舊結果 | 網路封包會延遲，舊的規劃結果不能蓋掉新的 |
| 執行中按鈕變「停止」 | 要能隨時喊停 |

這部分在電腦上用假的 MoveIt 測過整個流程（規劃 → 狀態 → 執行 / 放寬姿態 / 拒絕 / 取消），**還沒在真的 Gazebo + MoveIt 上跑**，下次第一件事就是驗證。

#### 這兩天的反思

- **AI 寫的比例很高**：韌體和 bridge 大部分是 AI 寫的。我做的是接線、量測、看 log 回報、判斷畫面對不對（「糊成一塊」、「三個都不太清楚」這些回饋推動了每一版改進）
- 所以我把「必須自己懂」列成表（[步驟 15 第 8 節](steps/15-teach-pendant.md)）：四元數轉換、透視投影、背面剔除的內積、Lambert 的 cos θ、FK 的矩陣連乘、為什麼 UDP / TCP 分開。口試問到要能自己講、自己推
- **除錯方法比上次更穩**：閃爍那題試了三種刷新方法都沒用，才回頭懷疑電源；這次學到「一次改一個變因、改完觀察」
- 電阻式觸控只能單點，做不到手機的兩指縮放；要的話得換電容式（GT911 / FT6236）。**硬體選擇決定了軟體能做什麼**

### 第 11 階段：末端鏡頭接上 ROS（12/19 ～ 12/21）

鏡頭要裝在手臂最末端（eye-in-hand），選了用 Wi-Fi 回傳的 ESP32-S3 CAM。目標是「鏡頭 → Wi-Fi → ROS topic → 另一個程式收得到」。詳細步驟和全部指令在[步驟 16](steps/16-esp32-camera.md)。

| 做到的 | 證據 |
| --- | --- |
| 燒錄 CameraWebServer，Wi-Fi 串流 | 控制台網頁出現，標題寫 OV3660（[57](<screenshots/57_鏡頭_CameraWebServer控制台_OV3660.png>)）；原本以為是 OV2640，看了才知道 |
| WSL 收得到串流 | `curl` 抓 3 秒收到 503 KB → 自己換算約 15 fps |
| 自己寫 ROS node | `esp32_cam.py`：背景執行緒讀串流、找 `FF D8`/`FF D9` 切出 JPEG、只留最新一張、15 Hz 發 `CompressedImage`；加了 ①～⑤ 狀態訊息（[59](<screenshots/59_鏡頭_esp32_cam狀態訊息1到5.png>)） |
| 另一個終端機收到 | `ros2 topic hz` 14.4 Hz（12/20 01:43） |

**除錯過程（這次最多）**：

1. 序列埠只有一行 `ESP-ROM` → 從燒錄 log 看到 `USB mode: USB-Serial/JTAG` 和 `CDC_ON_BOOT=0`，判斷是 `Serial` 沒走 USB
2. 鏡頭程式完全沒字 → 燒一個只印 hello 的程式，**把問題切成兩半**：序列埠好的，是鏡頭程式卡住
3. node 讀不到 → 不用 ROS、不用 OpenCV，直接用 `curl` 測串流：0 byte → 拔插 ESP32 後 503 KB，確定是舊連線佔住串流
4. node 有送、另一個終端機收不到（[58](<screenshots/58_鏡頭_卡關_node有送但另一個終端機收不到.png>)）→ 不再拿鏡頭測，改用 ROS 內建的 talker 和一個 20 KB 的假字串：**小訊息通、大訊息不通**，確定跟鏡頭無關，是 WSL mirrored 網路下 DDS 的問題
5. 原始影像 230 KB 太大 → 改送 ESP32 本來就有的 JPEG（約 6 KB），node 也不用解壓

**12/20 沒解完的**：最後收到 14.4 Hz，但那時開了很多視窗、試了 CycloneDDS / Fast DDS / Discovery Server，不確定是哪一個設定讓它通的。

**12/21 重現**：開乾淨的新視窗、只用原本的 CycloneDDS → 收到 12.7 Hz。順便查 `wslinfo --networking-mode` 是 **nat**，推翻了前一晚「mirrored 模式害的」的推測。真正的原因最可能是前一晚好幾次強制中斷留下的殘留程式、卡死的 daemon，加上各視窗設定不一致。**前一晚一邊改設定一邊測，越改越亂；隔天用最原始的設定重測一次就清楚了。**

#### 這兩天的反思

- **把問題縮到最小再測**是這次最大的收穫：用 hello 程式、curl、talker、20 KB 字串，一層一層排除，比一直重跑鏡頭快很多
- 也踩了很多「操作」的坑：在同一個視窗打第二個指令、以為沒印字就是卡住而按 Ctrl+C、只貼一段程式造成縮排錯誤。之後 node 都會加狀態訊息，看得到它在做什麼
- 凌晨兩點還在換設定，最後通了卻說不出原因，這不算真的懂。隔天重現才知道答案是「什麼都不用改」。下次一次只改一個變因、先清乾淨環境再測，改完記下來
- 推測要拿證據驗證：「mirrored 模式害的」聽起來很合理，但一行 `wslinfo` 就推翻了
- **12/21 凌晨的續集**：為了讓示教器連得上，把 WSL 改回 mirrored，結果影像又過不了 DDS（示教器相機頁 fps 0）。這次環境乾淨、一次只改一個變因，所以能清楚下結論：**NAT 下影像通、示教器不通；mirrored 下示教器通、影像不通**。前一晚的推測其實方向對，只是當時環境太亂沒辦法證明。兩個需求互相衝突，變成一個要取捨的工程問題（A 調 DDS／B 修示教器連線／C 影像不走 DDS）
- 同一晚還遇到：示教器螢幕全白 → 用「黑底介面 vs 全白」判斷出是韌體被蓋掉，不是接線；橋接程式縮排錯誤 → 手動跑程式看 Traceback 才找到

### 第 12 階段：深度相機避障 OctoMap（12/21 晚上）

在 r005 旁邊架一顆**固定的深度相機**（eye-to-hand），點雲交給 MoveIt 建 OctoMap（把空間切成 2.5 cm 小方塊，有點的方塊就是被佔住）。在手臂的路徑中間放一根柱子，**沒有寫任何程式告訴 MoveIt 哪裡有障礙物**，它規劃時自己繞過去。詳細在[步驟 11](steps/11-octomap.md)。

| 做到的 | 證據 |
| --- | --- |
| 自己的世界檔，載入感測器外掛 | `gz topic -l` 出現 `/camera/points` 等 4 個 topic |
| 點雲對齊 | 一開始整片立起來（[60 卡關](<screenshots/60_避障_卡關_點雲整片立起來.png>)）→ 改 `optical_frame_id` 後地板平躺、手臂那團點跟模型重疊（[61 對齊](<screenshots/61_避障_點雲對齊.png>)） |
| OctoMap 出現，手臂自己被扣掉 | 紫色方塊鋪滿地板，手臂周圍空一圈（[62 OctoMap](<screenshots/62_避障_OctoMap出現_手臂自己被扣掉.png>)） |
| 放柱子，規劃自動繞過 | 柱子變成藍綠色方塊（[63 柱子](<screenshots/63_避障_柱子進入OctoMap.png>)）；手臂伸到正前方、目標轉 90°，規劃出的軌跡從柱子上方越過，實際執行也沒撞到（[64 軌跡](<screenshots/64_避障_規劃軌跡越過柱子.png>)、[65 影片](<screenshots/65_避障_規劃並執行繞過柱子.mp4>)）；拿掉柱子再規劃，軌跡變成平掃（[66](<screenshots/66_避障_對照組_沒柱子軌跡平掃.png>)、[67 影片](<screenshots/67_避障_對照組_沒柱子規劃並執行.mp4>)） |

**解掉的卡關**：

1. `gz` 有 topic、ROS `hz` 沒數字 → 先測小訊息（`camera_info`、`clock`）有數字 → 確定是「大訊息過不了」，跟前兩天鏡頭影像是**同一個問題**。12/20 的實驗記得 Fast DDS 下大字串收得到 → 換 Fast DDS，點雲就過了。兩天前卡住的鏡頭問題也一起有了答案
2. 點雲整片立起來 → 地板和手臂的形狀都在，只是轉了 90° → 判斷是座標系標錯，不是資料錯，改 `optical_frame_id` 就好
3. 第一次測不出避障：手臂直立時轉 joint1 是原地轉，本來就碰不到柱子。**測試要設計成「不避障一定會撞」才有意義**

#### 反思

- 前兩天以為是「鏡頭的問題」，其實是「大訊息的問題」。這次點雲遇到一樣的症狀，一眼就認出來。把 12/20 的實驗記錄下來是有用的
- 同一晚順便重測鏡頭：mirrored + Fast DDS 下鏡頭影像 13.8 Hz、示教器相機頁 5 fps。**兩天前「示教器要 mirrored、影像要 NAT」的取捨，答案是換 DDS 而不是換網路模式**
- 問了一個好問題：「相機不是要在機械手臂上嗎？」想清楚了兩顆相機的分工：固定深度相機有距離、看全場，負責避障；末端 ESP32 鏡頭只有 2D、看近處，負責辨識和夾取。工業上也常這樣配

### 第 13 階段：物體辨識 A —— 看到紅方塊就走過去（12/21 晚上）

步驟 11 的深度相機繼續用：彩色畫面找紅色 → 同一個像素的深度 → 用相機內參換成 3D → TF 轉到手臂座標 → MoveIt 讓夾爪朝下停在正上方 5 cm。詳細在[步驟 12](steps/12-object-detection.md)。

| 做到的 | 證據 |
| --- | --- |
| 相機看到方塊 | 一開始方塊在視野外（[68 卡關](<screenshots/68_辨識_卡關_方塊在相機視野外.png>)），自己算視角：只看得到往下 6°～62°，方塊在 72° → 移到 (0.1, 0.25)（[69 看到](<screenshots/69_辨識_相機看到紅方塊.png>)） |
| 算出 3D 座標 | 位置 1 誤差 1.4 cm、位置 2 誤差 2.0 cm，都偏向相機那一側 |
| 手臂走過去，換位置也跟著走 | [70 座標＋到了](<screenshots/70_辨識_換位置_座標與手臂到了.png>)、[71 Gazebo](<screenshots/71_辨識_Gazebo手臂停在方塊正上方.png>) |

**解掉的卡關**：

1. 規劃失敗，把高度從 5 cm 改 12 cm 就成功 → 很像「太靠近方塊」。但我沒有直接接受，而是在程式裡加**自動診斷**（先問 IK 有沒有解、再檢查撞到什麼），結果是**手臂 6 節全部撞到 OctoMap**：程式自己又建了一份地圖，把手臂本身當成障礙物。拿掉那份之後 5 cm 也成功。**12 cm 會成功只是剛好，不是真正的原因**
2. 誤差有方向：都偏向相機 → 相機看到了方塊的側面，紅色中心被拉過去。這是系統誤差 → 改成**頂面法**（每個紅色像素都變成 3D 點，只留最高那層取平均），同一張畫面比較：中心法誤差 **1.2 cm** → 頂面法 **0.25 cm**，縮小約 5 倍。176 個紅色點裡有 72 個是側面，數字跟原因對得上（[72 頂面法 vs 中心法](<screenshots/72_辨識_頂面法vs中心法.png>)）

#### 反思

- 「改一個數字就好了」不等於找到原因。這次如果停在 12 cm，之後夾東西一定又會卡住
- 算視角、算誤差方向，都是先用數學預測、再跟實際對照，跟步驟 10 夾爪朝下一樣

### 第 14 階段：從「走到上方」到「真的夾起來」（12/26 ～ 進行中）

給 r005 加上臨時夾爪和手腕鏡頭，用兩種方式操作：手機遙控、自動夾放。詳細在[步驟 17](steps/17-auto-pick-phone.md)。

| 做到的 | 狀態 |
| --- | --- |
| 示教播放：錄 3 個點，照順序播放 | ✅ 12/26 實測 |
| 臨時夾爪開合、手腕鏡頭畫面 | ✅ 12/26 實測 |
| 手機遙控：手機移到哪，夾爪跟到哪 | ✅ 12/26 實測 |
| 自動夾放：自己找方塊、放進盒子 | ✅ 12/27 實測（第一版會半路掉，改用手腕鏡頭對準後成功） |

**我提出的想法和判斷**：

1. 前兩版手機遙控太靈敏、方向不直覺 → 我提出「手機就是手臂的最後一節」，像 LeRobot 的主從手臂，走不到就不動。改完才好操作
2. 自動夾放會半路掉 → 我判斷是滑掉，提出「先到物體上方，再換夾爪上的鏡頭看」。之後重現問題，確認是方塊被指尖撞歪、只夾到邊邊

**分工**：這階段的程式主要由 AI 撰寫，我負責提需求、實測、回報問題和決定方向。程式裡的觀念（狀態機、視線和平面求交點、模擬時間）還要自己弄懂，題目列在步驟 17 第 4 節。

📸 截圖和錄影待補（含移走盒子的測試）。

#### 反思

（等實測完自己寫）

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
| 嵌入式（12/07 補） | 沒碰過 ESP32 | 會接 SPI 螢幕與觸控、避開 strapping / PSRAM 腳位、看開機 log 判斷模式、懷疑到電源 |
| 3D 數學（12/07 補） | 只在課本看過矩陣 | 自己用四元數、投影、內積、外積畫出手臂；FK 和 TF 比對誤差 0.00 mm |

---

## 六、接下來的目標

1. ~~讓 r005_arm 進入 Gazebo，重跑 6 軸版的 MoveIt 設定~~ ✅ 12/05 完成；下一步用 Python 下座標讓 r005 走過去
2. 深度相機 + OctoMap：手臂自己看到障礙物並繞開
3. YOLO 辨識物體，把像素座標轉成手臂座標
4. **力控**：接觸感測器 + PID 讓夾力穩定在設定值，加雜訊也不抖
5. 實機：採購馬達與感測器、校正，做「有壓力感測 vs 沒有壓力感測」的對照實驗
6. **示教器**：先在真的 Gazebo + MoveIt 驗證「移動」頁；之後加旋鈕（EC11）點動與縮放、實體急停按鈕、Gazebo 虛擬相機畫面、錄資料標記（給第 14 步的模仿學習用）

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
| 10 示教器：接線 | [48 ESP32 與 ST7796](<screenshots/48_示教器_接線_ESP32與ST7796.jpg>)、[49 觸控改走 SPI3](<screenshots/49_示教器_接線_觸控改走SPI3.jpg>) | 螢幕 SPI2、觸控獨立 SPI3（共用 MISO 時觸控沒反應） |
| 10 示教器：TF 樹 | [50 view_frames](<screenshots/50_示教器_view_frames_TF樹.png>) | world → base_link → link1…link6 → tool0，bridge 要查的就是這條鏈 |
| 10 示教器：點雲 | [51 第一版糊成一塊](<screenshots/51_示教器_第一版點雲_糊成一塊.jpg>)、[52](<screenshots/52_示教器_點雲改良_模式1.jpg>)–[55 改良版不同模式](<screenshots/55_示教器_點雲改良_模式4.jpg>) | 只畫頂點看不出前後 → 加法向量、深度上色後仍不夠清楚 → 決定改畫三角面 |
| 10 示教器：三角面 | [56 v4 電腦模擬預覽](<screenshots/56_示教器_v4三角面渲染_電腦模擬預覽.png>) | 用 Python 照韌體的演算法先畫一次，燒錄前先驗證；抓到底座誤變青色的 bug |
| 11 鏡頭：控制台 | [57 CameraWebServer 控制台](<screenshots/57_鏡頭_CameraWebServer控制台_OV3660.png>) | ESP32-S3 CAM 燒錄成功、連上 Wi-Fi；鏡頭是 OV3660 |
| 11 鏡頭：ROS node | [59 狀態訊息 ①～⑤](<screenshots/59_鏡頭_esp32_cam狀態訊息1到5.png>) | 自己寫的 `esp32_cam.py` 連上串流、收到第一張 JPEG（6398 bytes）、持續發布 |
| 12 避障：點雲 | [60 點雲立起來（卡關）](<screenshots/60_避障_卡關_點雲整片立起來.png>) → [61 點雲對齊](<screenshots/61_避障_點雲對齊.png>) | 同一份資料只是座標系標錯：改 `optical_frame_id` 就平躺 |
| 12 避障：OctoMap | [62 OctoMap 出現](<screenshots/62_避障_OctoMap出現_手臂自己被扣掉.png>)、[63 柱子進入 OctoMap](<screenshots/63_避障_柱子進入OctoMap.png>) | 沒用程式加障礙物，相機看到就變成方塊；手臂自己被扣掉 |
| 12 避障：繞過柱子 | [64 規劃軌跡越過柱子](<screenshots/64_避障_規劃軌跡越過柱子.png>)、[65 影片](<screenshots/65_避障_規劃並執行繞過柱子.mp4>) | 半透明的軌跡從柱子上方越過，Gazebo 實際執行沒撞到；對照組沒柱子時軌跡低低平掃過去（[66 對照組](<screenshots/66_避障_對照組_沒柱子軌跡平掃.png>)、[67 影片](<screenshots/67_避障_對照組_沒柱子規劃並執行.mp4>)） |
| 13 辨識：看到 | [68 方塊在視野外（卡關）](<screenshots/68_辨識_卡關_方塊在相機視野外.png>) → [69 相機看到紅方塊](<screenshots/69_辨識_相機看到紅方塊.png>) | 自己算相機視角，把方塊移到看得到的地方 |
| 13 辨識：系統誤差 | [72 頂面法 vs 中心法](<screenshots/72_辨識_頂面法vs中心法.png>) | 同一張畫面：中心法誤差 1.2 cm → 頂面法 0.25 cm |
| 13 辨識：走過去 | [70 換位置：座標與手臂到了](<screenshots/70_辨識_換位置_座標與手臂到了.png>)、[71 Gazebo 手臂停在方塊正上方](<screenshots/71_辨識_Gazebo手臂停在方塊正上方.png>) | 誤差 1.4 / 2.0 cm；夾爪朝下停在正上方 5 cm |
| 11 鏡頭：卡關 | [58 node 有送但另一個終端機收不到](<screenshots/58_鏡頭_卡關_node有送但另一個終端機收不到.png>) | 左邊一直 ⑤ 已送出，右邊說 topic 不存在 → 問題在 DDS，不在鏡頭 |
| IK 手算 | [29 c2 與 q2](<screenshots/29_IK手算_c2與q2.jpg>)、[30 q1 與 FK 驗算](<screenshots/30_IK手算_q1與FK驗算.jpg>) | 兩桿手臂到 (1, 1)：c2 = 0 → q2 = ±90°、q1 = 0°，FK 驗算回到 (1, 1)；過程中抓到「acos 是反餘弦不是 a × cos」的誤解 |
| 卡關 | [08 Fixed Frame 錯誤](<screenshots/08_卡關_FixedFrame_map不存在.png>)、[09 Description Topic](<screenshots/09_卡關_DescriptionTopic設定.png>) → [16 修好後](<screenshots/16_卡關修好後_RViz狀態OK.png>) | 錯誤 → 原因 → 解法 |

r005_arm 的程式在 [`ws/r005_arm/`](../ws/r005_arm/)，示教器的程式在 [`ws/pendant/`](../ws/pendant/)，鏡頭的程式在 [`ws/r005_apps/r005_apps/esp32_cam.py`](../ws/r005_apps/r005_apps/esp32_cam.py) 和 [`ws/camera/`](../ws/camera/)。

---

## 附錄：相關檔案

- [詳細步驟（每個階段怎麼重做）](steps/)
- [步驟 15：示教器](steps/15-teach-pendant.md)
- [學習整理（觀念筆記）](notes.md)
- [專題論文（進行中）](thesis.md)
- [指令與程式架構複習網站](https://rekisss.github.io/bot/)
