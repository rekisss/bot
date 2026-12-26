# 15｜示教器：ESP32-S3 小螢幕 × ROS 2（延伸）

> 🧭 [總操作手冊](../guide.md) · [從零看懂](../basics.md) · [詳細步驟](README.md) · [學習整理](../notes.md) · [學習歷程](../portfolio.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**：手臂在電腦裡動，但我想要一台「拿在手上」的小螢幕：看得到手臂 3D 姿勢、關節角度、相機畫面，還能點一點叫 MoveIt 規劃、確認後才執行。這就是工廠手臂旁邊那台「示教器」的縮小版。它跟主線 10–14 平行，不影響進度，但用到的 FK、座標轉換、MoveIt action 都是主線會考的觀念。

建立：2026-12-06　｜　版本：v5（加「移動」頁：示教器叫 MoveIt 規劃 → 確認 → 執行）　｜　12/21：重新接線、重燒韌體、橋接改收 `/camera/image/compressed`；觸控 ✅ 修好（接線，見第 3 節）

> 給「完全沒碰過」的自己看：照順序做就能跑起來。卡住先看最後的「卡關紀錄」。
> 程式檔：[`ws/pendant/pendant.ino`](../../ws/pendant/pendant.ino)、[`ws/pendant/pendant_bridge.py`](../../ws/pendant/pendant_bridge.py)（電腦上在 WSL `~/pendant/`）
> 🔌 **ESP32-S3 每支腳的圖解（點一下看能不能接）**：[https://rekisss.github.io/bot/docs/esp32-pinout.html](https://rekisss.github.io/bot/docs/esp32-pinout.html)（原始檔 [`docs/esp32-pinout.html`](../esp32-pinout.html)）
> 學習過程（為什麼這樣設計、卡在哪）：[學習歷程第 10 階段](../portfolio.md#第-10-階段示教器1206--1207)

---

## 1. 這是什麼

一台手持的小螢幕，即時顯示 Gazebo / 實機手臂的狀態，之後會加上點動、急停、錄資料標記，變成真正的**示教器（teach pendant）**。

```
Gazebo / 實機 ──/joint_states、/tf──▶ pendant_bridge.py（WSL2）
                                        │  UDP 5005：關節、位姿、極限、目標姿態（小、快）
                                        │  TCP 5006：三角網格、相機影像（大、不能掉）
                                        ▼                ▲ UDP 回傳：目標點、執行、取消
                                  ESP32-S3 + 4 吋觸控螢幕（Wi-Fi）
                                        │
                     pendant_bridge.py ──MoveGroup action──▶ move_group（MoveIt）
                                       ──ExecuteTrajectory──▶ 控制器 → Gazebo 手臂動
```

**為什麼用 Wi-Fi 不用 USB**：ROS 2 跑在 WSL2，USB 要另外裝 usbipd 轉進去，而且轉進去之後 Arduino IDE 就抓不到板子。USB 只拿來供電。

---

## 2. 硬體

| 東西 | 型號 / 備註 |
| --- | --- |
| 開發板 | ESP32-S3-N16R8（16 MB Flash、8 MB PSRAM），44 腳，已焊排針 |
| 螢幕 | 4 吋 TFT、480×320、驅動 **ST7796S**、SPI、**電阻式觸控**（XPT2046）、型號 MSP4021 |
| 接線 | 公對母、母對母杜邦線；830 孔麵包板 |
| 之後要加 | EC11 旋轉編碼器、微動開關（致能鍵）、急停鈕（自鎖、旋轉復位、二路常閉）、5V 繼電器 |

---

## v7（12/22 凌晨，進行中，[PR #7](https://github.com/rekisss/bot/pull/7)）

> 12/26：示教播放 ✅ 實測。v7.2 寫好「辨識」頁（點選方塊）和「控制」頁（按控制台的按鈕），**還沒確認燒錄後能用**。要燒的是桌面「專題/pendant_v7_2」。

作者覺得只有 3D、相機常用 → 左邊欄改成 **3D／相機／儀表／任務／示教／辨識**。程式在 `pendant-v7` 分支（韌體 `ws/pendant/pendant.ino`、橋接 `ws/pendant/pendant_bridge.py`）。

| 頁 | 做什麼 | 狀態 |
| --- | --- | --- |
| 儀表 | 關節＋末端＋系統合併一頁 | ✅ 燒錄看得到 |
| 任務 | 回原點、夾爪朝下、辨識＋走過去（橋接自動開 `locate_object`）、停止、執行（先看殘影） | 🟡 走到物體 OK；之後回原點 99999（見下面 OctoMap 殘影） |
| 示教 | 記錄這點／刪最後／清空／播放（點存 `~/pendant/teach_points.json`） | ✅ 12/26 播放驗證過：3 點（原點、夾爪朝下、ready）每點等 6 軸誤差 < 2° 才走下一點，沒有 -4 |
| 辨識 | 相機畫面框物體、座標、走過去 | ⬜ |

12/22 凌晨的坑：
- 按鈕沒反應 → `start_all` 跑的還是舊橋接（換檔案不會自動套用）→ 清理後重開
- 播放 `-4`：Gazebo 比真實時間慢 → `start_all` 加 `trajectory_execution.allowed_execution_duration_scaling: 2.0`、`allowed_goal_duration_margin: 2.0`、`allowed_start_tolerance: 0.05`
- 「執行完成」≠ 手臂到了 → 播放改成看 `/joint_states` 等真的到
- 走到物體後回原點 **99999**：RViz 看到 OctoMap 裡有**手臂之前姿勢的殘影**（綠黃色一大團，形狀就是直立的手臂）→ 原點被自己的影子佔住。暫時：RViz「Clear octomap」；橋接已加「規劃失敗 → 清 OctoMap → 1.5 秒後重試」。**下次要從根本解：手臂移動時 OctoMap 沒扣乾淨**。12/26 重開後手臂不動時沒有殘影（self-filter 正常），還沒重現；再出現時先看等 10 秒會不會自己消失、`/camera/filtered_points` 移動中手臂身上有沒有點
- Gazebo `Failed to create OpenGL context` → `wsl --shutdown`

---

## 3. 接線（最終版）

螢幕和觸控**分開走兩組 SPI**（共用的話觸控讀不到，見卡關紀錄）。

表格順序 = **螢幕排針從左到右的實際順序**，照著一支一支接就不會錯。

| 第幾支 | 螢幕排針 | ESP32-S3 | 說明 |
| --- | --- | --- | --- |
| 1 | VCC | 3V3（建議之後改 5V） | 模組吃 3.3–5V |
| 2 | GND | GND | |
| 3 | CS | GPIO 10 | 螢幕 SPI2 |
| 4 | RESET | GPIO 9 | |
| 5 | DC/RS | GPIO 8 | |
| 6 | SDI (MOSI) | GPIO 11 | |
| 7 | SCK | GPIO 12 | |
| 8 | LED | 3V3 | 背光，不接會全黑 |
| 9 | SDO (MISO) | **不接** | 接了會干擾 |
| 10 | T_CLK | GPIO 15 | 觸控 SPI3 |
| 11 | T_CS | **GPIO 18** | 注意：排針上 T_CS 在 T_DIN 前面 |
| 12 | T_DIN | GPIO 16 | |
| 13 | T_DO | GPIO 17 | |
| 14 | T_IRQ | GPIO 7（可不接） | 程式目前沒用到 |

> 觸控 4 條在 ESP32 上是連續的 15、16、17、18，但螢幕那端是 T_CLK、T_CS、T_DIN、T_DO，**兩邊順序不同，線會交叉是正常的**。照位置一對一接（15、16、17、18）會三條全錯。
>
> ESP32 上排（USB 朝左，從右往左）：`3V3 3V3 RST 4 5 6 7 15 16 17 18 8 46 3 9 10 11 12 13 14 5Vin GND`

**不能接的腳（N16R8）**：35、36、37（被 PSRAM 用掉）、0、3、45、46（開機用）、19、20（USB）、43、44（序列埠）。
> 接到 GPIO 0 會開機直接進燒錄模式（`boot:0x0 DOWNLOAD`），程式不會跑。

**麵包板技巧**：ESP32 每支腳底下那一直排的空孔都相通，要分岔的兩條線直接插同一排就好，不需要公對公跳線。

---

## 4. Arduino IDE 設定（一次）

1. 開發板管理員裝 **esp32 by Espressif Systems**；程式庫管理員裝 **LovyanGFX**
2. 工具選單：

| 項目 | 設定 |
| --- | --- |
| 開發板 | ESP32S3 Dev Module |
| Flash Size | 16MB (128Mb) |
| PSRAM | OPI PSRAM |
| Partition Scheme | **16M Flash (3MB APP/9.9MB FATFS)**（中文字型很大，預設 1.3 MB 放不下） |
| 連接埠 | 板子標 COM／UART 的那個 USB-C 孔 |

3. `pendant.ino` 最上面改 `SSID`、`PASS`（只能 2.4 GHz）

觸控校正值已寫在程式裡（`touchCal`）。要重校正：用舊版的「開機按住螢幕 → 點 4 個箭頭」程式，把序列埠印出的 `CAL:` 8 個數字換上去。

---

## 5. 每次使用（照順序）

先關乾淨：`pkill -9 -f "gz sim"`，`ros2 node list` 應該是空的。

| 終端機 | 指令 | 看到什麼算對 |
| --- | --- | --- |
| 1 | `source ~/ros2_ws/install/setup.bash` → `ros2 launch r005_arm one_arm.launch.py` | Gazebo 的 r005 站著 |
| 2 | `source ~/ros2_ws/install/setup.bash` → `cd ~/pendant` → `python3 pendant_bridge.py` | 每個 link 的三角形數、`TCP 連上 ESP32`、`FK 自我驗證 … 正確 ✅` |
| 3（測相機） | `ros2 run image_tools cam2image --ros-args -p burger_mode:=true -r image:=/camera/image` | 相機頁有小烏龜 |
| 4（讓手臂動） | `ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.5, 0.3, -0.3, 0.0, 0.3, 0.0]}"` | 3D 頁手臂跟著動 |
| 4（測目標殘影） | `ros2 topic pub --once /pendant/ghost std_msgs/msg/Float64MultiArray "{data: [1.0, 0.5, -0.5, 0.0, 0.5, 0.0]}"` | 3D 頁出現青色線框 |

**要用「移動」頁（示教器叫 MoveIt）**：終端機 1 改成 `ros2 launch r005_moveit_config start_all.launch.py`（Gazebo + MoveIt 一起開），橋接程式開頭會印出 `規劃群組：xxx`。

`pendant_bridge.py` 裡的 `ESP_IP` 要等於小螢幕「系統」頁顯示的 IP（路由器重開可能會變）。

---

## 6. 畫面說明

| 分頁 | 內容 | 操作 |
| --- | --- | --- |
| 3D | 手臂三角面模型、地面陰影、工作範圍虛線圓、tool0 紅綠藍座標軸 | 筆拖曳旋轉；＋／−縮放；前／側／上；重置（自動對焦）；模式（實體 → 平滑 → 線框） |
| 移動 | 3D 畫面 + 黃色目標點（垂直線指到地面）+ 規劃狀態 | X±Y±Z± 移動目標 → 停手 0.4 秒自動規劃 → 看青色殘影和黃色路徑 → 綠色「執行」；執行中變紅色「停止」 |
| 相機 | ROS 影像 topic（預設 `/camera/image`） | — |
| 關節 | J1–J6 長條，兩端是 URDF 的極限，紅線是警戒區 | 點一列選取 → 3D 頁那一節變亮青色；再點一次取消 |
| 末端 | tool0 的 X/Y/Z（mm）、Roll/Pitch/Yaw（度） | — |
| 系統 | 連線狀態、封包數、三角形數、IP、Wi-Fi 訊號 | — |

**顏色意思**：橘／灰 = 一般零件；**紅** = 該關節離極限 < 10°；**亮青** = 選取中；**青色線框** = MoveIt 規劃的目標姿態（到達或 20 秒後消失）。
**標題右邊的圓點**：🟢 有收到 ROS 資料、🔴 斷線。

### 移動頁怎麼用

1. 進「移動」頁，黃色目標點會在手臂末端（tool0）
2. 按方向鍵移動目標：紅 = X、綠 = Y、藍 = Z（跟畫面上的座標軸同色）；「步距」切換 5mm／1cm／5cm
3. 停手 0.4 秒 → 橋接程式請 MoveIt **只規劃不執行**（`plan_only = True`）
4. 標題出現「可執行 0.8s」→ 看青色殘影（終點姿勢）和黃色路徑有沒有怪怪的
5. 確認沒問題才按綠色「**執行**」；執行中按紅色「**停止**」
6. 「回末端」：目標點回到現在的末端；「取消」：清掉規劃

| 標題顯示 | 意思 |
| --- | --- |
| 可執行（姿態放寬） | 保持現在的夾爪姿態搆不到，放寬姿態後找到解 → 終點姿態會變，要看殘影確認 |
| 搆不到（沒有 IK 解） | 目標在工作範圍外，或這個姿態轉不過去 |
| 目標會碰撞 | 終點會撞到自己或環境 |
| 手臂動過了，請重新規劃 | 規劃之後手臂被別的指令動過（> 0.05 rad），舊規劃的起點已經不對 |
| MoveIt 沒開 | 要用 `start_all.launch.py`，不是 `one_arm.launch.py` |

**安全設計**：規劃和執行分開、看到殘影才能按、一份規劃只能執行一次、手臂動過就作廢、速度只用 30%。螢幕上的「停止」是**軟體停止**，實機一定還要有**硬體急停**（切伺服電源）。

---

## 7. 通訊格式

| 封包 | 通道 | 內容 |
| --- | --- | --- |
| `J,…` | UDP | 6 個關節角度（度） |
| `Q,…` | UDP | 8 個 link 的 x y z qx qy qz qw（相對 world） |
| `E,…` | UDP | tool0 的 x y z（mm）roll pitch yaw（度） |
| `L,…` | UDP | 每個關節的下限、上限（度），每 2 秒一次 |
| `G,…` | UDP | 目標姿態，格式同 Q；`G,0` = 清掉 |
| `W,…` | UDP | 規劃路徑：末端經過的點 x y z…（最多 30 個）；`W,0` = 清掉 |
| `S,狀態,數值,放寬` | UDP | 規劃狀態：0 待命、1 規劃中、2 可執行（數值 = 秒數）、3 失敗（數值 = error code）、4 執行中、5 完成、6 執行失敗、7 MoveIt 沒開 |
| `T,x,y,z` | UDP（ESP32 → 橋接） | 新的目標點（world，公尺） |
| `X` / `C` | UDP（ESP32 → 橋接） | 執行 / 取消（執行中 = 停止） |
| `T` | TCP | 一個零件的網格：[link][頂點數][面數][頂點 x y z nx ny nz][面 a b c] |
| `I` | TCP | 一張 JPEG |

TCP 每筆格式：`[種類 1 byte][長度 4 bytes][內容]`。
ESP32 從收到的封包記住橋接程式的 IP 和 port，指令就回傳到那裡（橋接程式用同一個 UDP socket 收發）。

---

## 8. ⚠️ 必須自己懂（口試會問）

| 觀念 | 程式哪裡 | 自我測驗 |
| --- | --- | --- |
| 正運動學 FK | `pendant_bridge.py` 的 `Chain.fk()` | 從 world 到 tool0 要乘哪幾個矩陣？固定關節和轉動關節差在哪？ |
| 齊次轉換 | `homog()`、ESP32 的「先旋轉再平移」 | p_world = R·p_local + t，順序反過來會怎樣？ |
| Rodrigues 公式 | `axis_angle_mat()` | 繞 z 軸轉 90°，代進去算出 Rz(90°) |
| 四元數旋轉 | ESP32 `qrot()` | 為什麼不用尤拉角？（萬向鎖） |
| 法向量只轉不平移 | `rotCam()`、`n @ R.T` | 方向向量加平移會發生什麼事？ |
| 外積求法向量 | `processLink()` | 兩條邊的順序對調，法向量會怎樣？ |
| 內積 = cos θ | 背面剔除、打光 | 內積 < 0 代表什麼？ |
| 透視投影 | `project()` | 為什麼要除以深度 D？ |
| 畫家演算法 | `qsort` 排序後畫 | 兩個三角形交錯時為什麼會出錯？Z-buffer 怎麼解決？ |
| 影子 | z 設 0 投影到地面 | 這是什麼投影？（正交投影到 XY 平面） |
| MoveIt 的目標 = 限制條件 | `make_goal()` | 位置限制是「一顆 5 mm 的小球」，為什麼不是一個點？姿態限制放寬會發生什麼事？ |
| 規劃 vs 執行 | `plan_only = True`、ExecuteTrajectory | 為什麼工業示教器一定要分成兩步？ |
| action 和 topic 的差別 | `ActionClient` | action 有哪三個部分？（goal、feedback、result）為什麼規劃要用 action？ |

---

## 9. 卡關紀錄

| 日期 | 問題 | 原因 | 解法 |
| --- | --- | --- | --- |
| 12/06 | 序列埠只印 `boot:0x0 (DOWNLOAD…) waiting for download` | GPIO 0 被拉低（長紅線接到上排 0 號腳） | 拔掉，上排的腳都不要接 |
| 12/06 | 觸控完全沒反應，`n=0, x=-1` | 螢幕 SDO 佔住共用的 MISO，觸控回不了資料 | 觸控改走獨立的 SPI3（15/16/17/18），螢幕 SDO 不接 |
| 12/06 | 觸控位置不準 | 第一次校正第 2 個點按歪 | 用指甲對準箭頭尖端重新校正 |
| 12/06 | `'LGFX' does not name a type`、`'lgfx' has not been declared` | 只貼片段，把 `#include <LovyanGFX.hpp>` 蓋掉了 | 一律整份貼上 |
| 12/06 | `expected '}' at end of input` | 手機複製被截斷 | 用程式碼區塊右上角的複製鍵，或直接下載檔案 |
| 12/06 | 加了 Wi-Fi 之後螢幕一直閃 | Wi-Fi 省電模式一陣一陣抽電，3.3V 掉壓，背光跟著暗 | `WiFi.setSleep(false)`、降發射功率；之後螢幕 VCC 改接 5V |
| 12/06 | 畫面重畫時閃爍 | 每次先塗黑再畫 | 改用 Sprite（PSRAM 裡畫好再一次推上去） |
| 12/06 | `Sketch 太胖了 117%` | 中文字型太大，預設分區只給程式 1.3 MB | Partition Scheme 改 3MB APP |
| 12/06 | 3D 點雲糊成一團 | 點和點之間有縫、前後疊在一起、手臂太小 | 改畫三角面 + 畫家演算法 + 打光 + 自動對焦 |
| 12/07 | 螢幕沒東西，橋接沒有 `TCP 連上` | `ESP_IP` 少一段（寫成 192.168.119） | IP 一定是四組數字，照「系統」頁填 |
| （預防） | 移動頁按了沒反應（標題一直是「規劃中」） | WSL2 的網路沒把 ESP32 回傳的封包轉進來 | 先確認橋接有印 `規劃群組`；還是不行就把 WSL2 改成 mirrored 網路模式 |
| 12/21 | 示教器螢幕全白（不是黑底的介面） | 板子裡的程式被換掉了（12/17～18 做 STM32 UART 測試時用同一塊 ESP32-S3） | 重燒 `pendant.ino`（設定見第 4 節）。判斷法：示教器程式一開機是**黑底**「連線 Wi-Fi 中...」，全白 = 程式根本沒在畫 |
| 12/21 | 燒錄時 `Could not open COM8, the port is busy or doesn't exist` | COM8 是鏡頭板的；或序列埠監控視窗佔住 | 關序列埠視窗、只插示教器、看連接埠選單哪個 COM 出現 |
| 12/21 | 有介面但「等待電腦來找...」 | WSL 是 **NAT**（`hostname -I` 是 172.x），ESP32 的廣播進不來 | `.wslconfig` 改回 mirrored（見第 5 節前提）→ `wsl --shutdown` → `hostname -I` 變 192.168.1.x |
| 12/21 | 改完 mirrored 還是等不到資料 | 橋接程式一啟動就當掉：`AttributeError: 'PendantBridge' object has no attribute 'send_image'` | 新貼的 `send_image` 縮排錯（跑出 class 外）→ `def` 前面剛好 4 格、跟 `def on_image` 對齊；先手動 `cd ~/pendant && python3 pendant_bridge.py` 看錯誤 |
| 12/21 | 相機頁只出現一張靜止畫面、fps 0 | mirrored 模式下 CycloneDDS 傳不過影像這種大訊息（只偶爾擠過一張） | ✅ 12/21 晚上：所有程式改 Fast DDS（`~/.bashrc` 加 `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`）→ 相機頁 5 fps |
| 12/21 | 觸控沒反應，`touch_test` 讀到 x、y、z1 全是 0；手碰到背面接腳數字會跳 | 觸控線沒接觸到（腳懸空）＋排針上 T_CS 在 T_DIN 前面，照位置接會接錯 | 照第 3 節「排針順序」表重接，觸控 4 條換新杜邦線並拉一下確認卡緊 → ✅ 有反應。中途螢幕忽白忽好也是同一種接觸不良 |
---

## 10. 下一步

1. 螢幕 VCC 改接 5V
2. ✅ 相機頁：橋接收 ESP32-CAM 的 `/camera/image/compressed`，Fast DDS 下 5 fps（12/21）。想更順可以把橋接的 `CAM_W/CAM_H` 或 JPEG 品質調低
2-1. 觸控修好（12/21 重新接線後沒反應）
3. ✅ 示教器 → MoveIt 規劃／執行（12/07）
4. 接上 EC11 旋鈕：轉旋鈕移動目標點、縮放 3D 畫面
5. 急停迴路：NC 接點控制繼電器切伺服電源，另一組 NC 接 ESP32
6. 錄製頁：LeRobot 錄資料時標記成功／失敗
7. 畫 PCB、做外殼
