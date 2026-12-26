# 16｜末端鏡頭：ESP32-S3 CAM × ROS 2（延伸）

> 🧭 [總操作手冊](../guide.md) · [從零看懂](../basics.md) · [詳細步驟](README.md) · [學習整理](../notes.md) · [學習歷程](../portfolio.md) · [17 自動夾放＋手機遙控 →](17-auto-pick-phone.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**：手臂最末端要裝一顆鏡頭（eye-in-hand），用 Wi-Fi 把畫面送回電腦，變成 ROS 的 topic，之後 12 的物體辨識、11 的避障都從這裡拿影像。這一步做的是「鏡頭 → Wi-Fi → ROS」這條路。Gazebo 裡也要裝一顆位置一樣的「分身鏡頭」，模擬和實機才能用同一套程式。

建立：2026-12-19 ～ 12-21　｜　狀態：✅ A（實體鏡頭 → ROS）過關：12/21 用**平常的 CycloneDDS** 重現成功（12.7 Hz）；B（Gazebo 分身）⬜

> 給「完全沒碰過」的自己看：照順序做就能重做一次。卡住先看最後的「卡關紀錄」，這一步踩的坑很多。
> 程式檔：
> - ROS node：[`ws/r005_apps/r005_apps/esp32_cam.py`](../../ws/r005_apps/r005_apps/esp32_cam.py)（電腦上 `~/ros2_ws/src/r005_apps/r005_apps/esp32_cam.py`）
> - ESP32 韌體：[`ws/camera/CameraWebServer/CameraWebServer.ino`](../../ws/camera/CameraWebServer/CameraWebServer.ino)（只放改過的主程式，其他檔用 Arduino 範例的）
> - DDS 設定：[`ws/camera/`](../../ws/camera/)（`fastdds.sh`、`fastdds_lo.xml`、`cyclonedds.xml`）

---

## 1. 整條路長什麼樣

```
OV3660 鏡頭 ─▶ ESP32-S3 CAM（CameraWebServer 韌體）
                 │  port 80：控制台網頁（改解析度、畫質）
                 │  port 81：/stream，MJPEG 串流（一張接一張的 JPEG）
                 ▼  Wi-Fi（同一台路由器）
WSL2 ─ esp32_cam.py（ROS node）
         │  背景執行緒：讀串流 → 找 FF D8 … FF D9 切出一張 JPEG → 只留最新一張
         │  計時器 15 Hz：包成 sensor_msgs/CompressedImage 發出去
         ▼
     /camera/image/compressed ──▶ rqt_image_view、之後的 YOLO、示教器相機頁
```

| 為什麼這樣設計 | 原因 |
| --- | --- |
| 用 Wi-Fi 不用 USB | 鏡頭裝在手臂末端會一直轉，拉線會纏；ROS 在 WSL2，USB 要另外轉進去 |
| 送 `CompressedImage`，不送 `Image` | ESP32 送來的本來就是 JPEG（QVGA 一張約 6 KB）。解壓成原始影像會變 230 KB（320×240×3），大 30 幾倍，DDS 在我的 WSL 上傳不過去 |
| 背景執行緒 + 只留最新一張 | 串流是照順序讀的，如果處理得比鏡頭慢，舊畫面會一直堆，延遲越來越大 |
| 自己切 JPEG，不用 OpenCV `VideoCapture` | `VideoCapture` 讀 MJPEG 有時候會默默卡住、什麼都不印，看不出卡在哪 |

---

## 2. 硬體

| 東西 | 內容 |
| --- | --- |
| 開發板 | ESP32-S3 CAM（12/18 買的），晶片 ESP32-S3 (QFN56) rev v0.2、**內建 8 MB PSRAM** |
| 鏡頭 | **OV3660**（300 萬畫素）。原本以為是 OV2640，控制台標題寫 `ESP32 OV3660` 才知道 |
| MAC | `e0:72:a1:fb:ff:cc`（路由器設 DHCP 保留用） |
| IP | **不固定**，拔插後會變：12/19 是 `.116`、12/21 是 `.114`。每次先查（見 3-8） |
| USB | 插的是晶片**原生 USB 孔**（燒錄 log 顯示 `USB mode: USB-Serial/JTAG`），電腦上是 COM8 |
| 板子上的按鍵 | **沒有 RST 鍵** → 要重開就拔插 USB |
| 一起買的 | VL53L5CX 8×8 測距模組（還沒接） |

---

## 3. A1：燒錄 CameraWebServer

### 3-1 開範例、另存

1. Arduino IDE：**檔案 → 範例 → ESP32 → Camera → CameraWebServer**
2. 馬上 **檔案 → 另存新檔**，存到 `文件\Arduino\esp32s3_cam_stream`（不存的話它在暫存資料夾，IDE 一關就不見了，12/19 就發生過一次）

### 3-2 改 4 個地方

| # | 在哪 | 改成 |
| --- | --- | --- |
| 1 | `board_config.h` 分頁 | 只留 `#define CAMERA_MODEL_ESP32S3_EYE` 沒有 `//`，其他型號全部加 `//`（同時開兩個會編譯失敗） |
| 2 | `.ino` 最上面 | `ssid`、`password` 填 **2.4 GHz** 的 Wi-Fi（名字有 `_5G` 的連不上） |
| 3 | `setup()` 第二行 | 加 `delay(3000);`，等序列埠接上 |
| 4 | `loop()` | 整個換成每 2 秒印一次 Wi-Fi 狀態和 IP |

改好的主程式在 [`ws/camera/CameraWebServer/CameraWebServer.ino`](../../ws/camera/CameraWebServer/CameraWebServer.ino)，可以直接對照。`loop()` 長這樣：

```cpp
void loop() {
  Serial.print("WiFi 狀態: ");
  Serial.print(WiFi.status());        // 3 = 已連線
  Serial.print("  IP: ");
  Serial.println(WiFi.localIP());
  delay(2000);
}
```

> 程式裡已經有 `#if defined(CAMERA_MODEL_ESP32S3_EYE)` → `set_vflip`，代表範例認得這個型號，畫面方向會自動翻正。OV3660 另外還有一段 `if (s->id.PID == OV3660_PID)` 調亮度和飽和度。

### 3-3 工具選單

| 項目 | 設定 | 選錯會怎樣 |
| --- | --- | --- |
| 開發板 | ESP32S3 Dev Module | — |
| **USB CDC On Boot** | **Enabled** | 序列埠只印 `ESP-ROM:esp32s3-20210327` 一行，之後全空白 |
| PSRAM | OPI PSRAM | `Camera init failed`，或退回小解析度 |
| Partition Scheme | Huge APP (3MB No OTA) | 程式放不下 |
| 連接埠 | 鏡頭板的 COM（12/19 是 COM8） | 燒到別塊板子（示教器也是 ESP32-S3！） |

> ⚠️ 兩塊 ESP32-S3 同時插著時，**燒錄前一定看連接埠**。燒錯的話，示教器程式在 [`ws/pendant/pendant.ino`](../../ws/pendant/pendant.ino)，用示教器的設定燒回去就好。

### 3-4 燒錄、看序列埠

1. 按 **上傳**。最後出現 `Hash of data verified.` + `Hard resetting via RTS pin...` 就是燒好了
2. 拔插 USB（沒有 RST 鍵）→ **馬上**開序列埠監控視窗，右下角 **115200**

成功長這樣：

```
ESP-ROM:esp32s3-20210327
Build:Mar 27 2021
rst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)
...
WiFi connecting.....
WiFi connected
Camera Ready! Use 'http://192.168.1.116' to connect
WiFi 狀態: 3  IP: 192.168.1.116
WiFi 狀態: 3  IP: 192.168.1.116
```

| 停在哪 | 意思 | 怎麼修 |
| --- | --- | --- |
| 只有 `ESP-ROM:...` 一行 | 程式的 `Serial` 沒走 USB | USB CDC On Boot → Enabled，**重新燒錄** |
| `boot:0x0 (DOWNLOAD...)` | 進了燒錄模式 | 插電時不要按 BOOT 鍵，拔插一次 |
| 什麼都沒有（連 hello 測試也沒有） | 序列埠設定問題 | 先燒最小程式測（見 3-5） |
| `Camera init failed with error 0x...` | 型號 / 腳位對不上 | 換 `board_config.h` 的型號，或照賣場腳位表 |
| 一直 `WiFi connecting.....` | 連不上 Wi-Fi | SSID 換成 2.4 GHz 那個 |
| `WiFi 狀態: 3  IP: ...` | ✅ | 進 3-6 |

### 3-5 除錯技巧：序列埠沒字時，先燒最小程式

把問題切成兩半：是「序列埠設定」壞，還是「鏡頭程式」卡住。**檔案 → 新增**：

```cpp
void setup() { Serial.begin(115200); }
void loop()  { Serial.println("hello"); delay(1000); }
```

工具選單不動，燒進去。每秒有 `hello` → 序列埠沒問題，是鏡頭程式卡住；沒有 → 序列埠設定問題。12/19 就是靠這招確認 USB CDC 已經好了。

### 3-6 控制台與串流

| 網址 | 是什麼 |
| --- | --- |
| `http://192.168.1.<IP>` | 控制台（port 80）：解析度、畫質、亮度、翻轉。可以跟 ROS 同時開 |
| `http://192.168.1.<IP>:81/stream` | MJPEG 串流（port 81）：**同一時間只能給一個人** |

![控制台](<../screenshots/57_鏡頭_CameraWebServer控制台_OV3660.png>)

✅ **A1 過關條件**：瀏覽器打開 `:81/stream` 看得到畫面。

> ⚠️ **最重要的限制**：串流一次只服務一個連線。ROS node 在讀的時候，瀏覽器的 `:81/stream` 會一直轉圈（這是正常的）；反過來，瀏覽器開著串流，ROS node 就讀不到。看畫面一律從 ROS 這邊看（`rqt_image_view`）。

### 3-7 改畫質（不用重燒）

控制台（port 80，**不要按 Start Stream**）左邊選單：

| 設定 | 預設 | 建議 | 說明 |
| --- | --- | --- | --- |
| Resolution | QVGA (320×240) | **VGA (640×480)** | YOLO 常用輸入也是 640 |
| Quality | 12 | **10** | 數字越小越清楚、檔案越大；**不要低於 8**，ESP32 記憶體會塞不下而掉幀 |

| 解析度 | 清晰度 | 每秒張數 | 適合 |
| --- | --- | --- | --- |
| QVGA 320×240 | 普通 | 約 15 | 測試 |
| VGA 640×480 | 好 | 約 10～15 | 專題用 |
| SVGA 800×600 以上 | 更好 | 可能 < 5 | 拍照，不適合即時 |

網頁改的設定重開就消失。要永久：`.ino` 的 `s->set_framesize(s, FRAMESIZE_QVGA);` 改成 `FRAMESIZE_VGA` 再燒。

### 3-8 IP 會變：每次怎麼查、之後怎麼固定

拔插 ESP32 後路由器（DHCP）可能發新 IP，node 會印 `No route to host`。12/21 決定**先不固定**，每次開工先查：

| 方法 | 做法 |
| --- | --- |
| Arduino 序列埠（最準） | 連接埠選鏡頭板 → 序列埠監控視窗 115200 → `loop()` 每 2 秒印 `WiFi 狀態: 3  IP: 192.168.1.xxx` |
| 用 MAC 找（不用開 Arduino） | `ip neigh \| grep -i e0:72:a1`，有印出來的話前面那串就是 IP |

之後想固定，二選一：

| | A. 路由器 DHCP 保留 | B. 寫死在 ESP32 程式 |
| --- | --- | --- |
| 做法 | 路由器管理頁（通常 `http://192.168.1.1`）→「DHCP 保留 / 靜態 IP 分配 / IP-MAC 綁定」→ MAC `e0:72:a1:fb:ff:cc` 綁一個 IP | `WiFi.begin()` 上一行加下面那段，重新燒錄 |
| 需要 | 路由器帳密 | PowerShell `ipconfig` 查「預設閘道」；先 `ping -c 2 192.168.1.200` 確認沒人用 |
| 缺點 | 每台路由器介面不同 | 換 Wi-Fi 環境要改程式 |

```cpp
  IPAddress local_IP(192, 168, 1, 200);
  IPAddress gateway(192, 168, 1, 1);     // ← 換成 ipconfig 的預設閘道
  IPAddress subnet(255, 255, 255, 0);
  IPAddress dns(8, 8, 8, 8);
  WiFi.config(local_IP, gateway, subnet, dns);
```

---

## 4. A2：WSL 連得到鏡頭嗎

三個檢查，**由淺到深**：

```bash
ping -c 3 192.168.1.116
```
有 `64 bytes from ...` → 網路通。

```bash
curl -m 3 http://192.168.1.116/status | head -c 150
```
印出 `{"0x3400":...` 一串 → 控制台（port 80）通。這個不會跟串流搶。

```bash
curl -v -m 3 http://192.168.1.116:81/stream -o /tmp/stream.bin; ls -l /tmp/stream.bin
```
跑完出現 `curl: (28) Operation timed out` 是正常的（串流不會自己結束）。看檔案大小：

| 結果 | 意思 |
| --- | --- |
| `< HTTP/1.1 200 OK`、檔案幾百 KB（12/20：3 秒 503 KB ≈ 15 fps） | ✅ 串流正常 |
| `Connected ... port 81` 之後沒資料、或檔案不存在 | 串流被舊連線佔著 → 拔插 ESP32 |
| `Failed to connect` | port 81 連不上，或 IP 換了 |

> 這招很好用：**不經過 OpenCV、不經過 ROS**，直接確認問題在不在 ESP32 那一端。

---

## 5. A3：ROS node 讀串流、發 topic

### 5-1 建檔

```bash
code ~/ros2_ws/src/r005_apps/r005_apps/esp32_cam.py
```

內容整份貼 [`ws/r005_apps/r005_apps/esp32_cam.py`](../../ws/r005_apps/r005_apps/esp32_cam.py)（**Ctrl+A 全選刪掉再整段貼**，不要只貼一段，12/20 就因為只換一段而縮排錯誤）。

### 5-2 註冊到 `setup.py`

```bash
code ~/ros2_ws/src/r005_apps/setup.py
```

`console_scripts` 要長這樣，**兩行都要包在 `[ ]` 裡**：

```python
    entry_points={
        'console_scripts': [
            'r005_goto = r005_apps.r005_goto:main',
            'esp32_cam = r005_apps.esp32_cam:main',
        ],
    },
```

### 5-3 build、確認

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-select r005_apps && source install/setup.bash
ros2 pkg executables r005_apps
```

看到 `r005_apps esp32_cam` 和 `r005_apps r005_goto` 就成功。之後只改 `esp32_cam.py` 不用重新 build（`--symlink-install`），但**改 `setup.py` 一定要**。

語法先自己檢查（省一次跑起來才噴錯）：

```bash
python3 -m py_compile ~/ros2_ws/src/r005_apps/r005_apps/esp32_cam.py && echo OK
```

壓縮影像給 rqt 看，要裝外掛（一次）：

```bash
sudo apt install ros-jazzy-image-transport-plugins
```

### 5-4 執行（兩個視窗）

> 先確認：**瀏覽器沒開著 `:81/stream`**；剛拔插過 ESP32 最保險。

**終端機 1**（跑起來就**不要再碰**，游標停著不動就是正常在跑）：

```bash
ros2 run r005_apps esp32_cam --ros-args -p url:=http://192.168.1.116:81/stream
```

成功會依序印出：

```
[INFO] [esp32_cam]: ① node 啟動，publisher 已建立
[INFO] [esp32_cam]: ② 連線到 http://192.168.1.116:81/stream ...
[INFO] [esp32_cam]: ③ 串流連上了
[INFO] [esp32_cam]: ④ 收到第一張 JPEG，6398 bytes
[INFO] [esp32_cam]: ⑤ 已送出 30 張
[INFO] [esp32_cam]: ⑤ 已送出 60 張
```

![node 狀態訊息](<../screenshots/59_鏡頭_esp32_cam狀態訊息1到5.png>)

| 停在哪 | 意思 |
| --- | --- |
| ② 之後 `鏡頭斷線：timed out` | port 81 沒回應：串流被佔、或 ESP32 要重開 |
| `鏡頭斷線：<urlopen error [Errno 113] No route to host>` | IP 換了 → 序列埠看新 IP |
| ③ 之後一直沒有 ④ | 連上了但收不到 JPEG |
| 一直 ⑤ | ✅ node 這端完全正常 |

**終端機 2**（**另開一個視窗**，不是在終端機 1 打）：

```bash
ros2 topic hz /camera/image/compressed
```

12/20 01:43 的結果：

```
average rate: 14.438
        min: 0.044s max: 0.289s std dev: 0.02533s window: 77
```

看畫面：

```bash
ros2 run rqt_image_view rqt_image_view
```

左上角選 `/camera/image/compressed`（空的就按旁邊 🔄）。

✅ **A3 過關條件**：終端機 2 的 `hz` 有數字、rqt 看得到畫面。

> 停 node：終端機 1 按**一次** Ctrl+C，等它自己結束。連按好幾次（或出現 `Aborted`）容易留下殘留程式，害下一次 DDS 卡住。

---

## 6. DDS 環境：為什麼另一個終端機一直收不到（12/21 解開）

### 6-0 結論（12/21）

**平常的 CycloneDDS 就能用，不用 Fast DDS、不用 Discovery Server、不用 `fastdds.sh`。**

12/21 開兩個乾淨的 Ubuntu 視窗、不 source `fastdds.sh`，`hz` 收到 12.7 Hz。同時查到：

```
$ wslinfo --networking-mode
nat
$ echo "$RMW_IMPLEMENTATION | $CYCLONEDDS_URI | $ROS_DISCOVERY_SERVER"
rmw_cyclonedds_cpp | file:///home/rekis/cyclonedds.xml |
```

| 12/20 凌晨以為的 | 實際上 |
| --- | --- |
| WSL 是 mirrored 模式，大封包在 Windows 那層被丟掉 | WSL 是 **NAT**（`.wslconfig` 找不到，用的是預設值），mirrored 不是原因 |
| CycloneDDS 傳不了大訊息，要換 Fast DDS | 不用換 |
| **真正的原因（最可能）** | 好幾次 Ctrl+C / `Aborted` 留下的殘留程式、卡死的 ros2 daemon、各視窗設定不一致（有的 source 了 `fastdds.sh` 有的沒有），再加上中途改過 `cyclonedds.xml`，把環境搞亂了 |

教訓：**環境怪怪的時候，先 `wsl --shutdown` 清乾淨、用最原始的設定測一次，再開始改設定**。12/20 是反過來，一邊改設定一邊測，改越多越亂。

> ⚠️ 連帶影響：示教器的自動連線（12/07）是靠 mirrored 模式。現在是 NAT，示教器可能連不上了，要重新測。

### 6-0-1 改回 mirrored 之後（12/21 凌晨）

示教器要 mirrored 才連得上（NAT 下 `hostname -I` 是 `172.30.75.245`，ESP32 的廣播進不來）。改回 mirrored 的做法（在 **Ubuntu** 裡建檔最簡單，不會被存成 `.txt`）：

```bash
printf '[wsl2]\nnetworkingMode=mirrored\n' > /mnt/c/Users/User/.wslconfig && cat /mnt/c/Users/User/.wslconfig
```

系統管理員 PowerShell：`Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow` → `wsl --shutdown`。確認：`wslinfo --networking-mode` 是 `mirrored`、`hostname -I` 是 `192.168.1.113`。

結果：

| | NAT | mirrored |
| --- | --- | --- |
| 示教器自動連線 | ❌ | ✅ |
| 鏡頭 node 自己讀串流（⑤） | ✅ | ✅ |
| 影像經 DDS 給別的程式（`hz`、示教器相機頁） | ✅ 12.7 Hz | ❌ `hz` 沒數字、示教器相機頁 fps 0（只擠過一張） |

所以 **mirrored + CycloneDDS（只走 lo）時，小訊息（關節、位姿）傳得過去，影像這種大訊息傳不過去**。12/20 凌晨猜的「大訊息傳不過」是對的現象，只是那晚的環境太亂沒能確認。

**待選的方向**（12/21 還沒決定）：

| 方向 | 做法 | 優缺點 |
| --- | --- | --- |
| A. 留在 mirrored，調 CycloneDDS | 找出 mirrored 下大封包被丟的原因（`/big` 20 KB 字串測試） | 治本，不確定調不調得好 |
| B. 留在 NAT，修示教器連線 | Windows port 轉發（`netsh interface portproxy`），或改成示教器主動連電腦 | DDS 完全不用動 |
| C. 影像不走 DDS | 鏡頭 node 用 TCP 直接把 JPEG 給橋接程式 | 示教器一定看得到，但 YOLO 之後還是要 DDS 拿影像 |

**12/21 晚上的結論：選 A 的變形 —— 留在 mirrored，改用 Fast DDS。** 做步驟 11 時點雲（約 1 MB）也遇到同一個問題，換 Fast DDS 後 `/camera/points` 有數字（約 2 Hz）。Fast DDS 在同一台電腦上走共享記憶體，不經過 mirrored 的網路。12/20 凌晨 `/big` 在 Fast DDS 下收得到，其實就是答案，只是那晚太亂沒認出來。
**✅ 12/21 21:43 重測通過**：Fast DDS 寫進 `~/.bashrc`、`wsl --shutdown` 重開之後，`esp32_cam` → `ros2 topic hz /camera/image/compressed` **13.8 Hz**（比 NAT + CycloneDDS 的 12.7 Hz 還快），示教器相機頁有畫面、**5 fps**。**網路取捨結案：mirrored + Fast DDS，鏡頭和示教器都能用。**

> 注意：所有程式要同一套 RMW。`.bashrc` 改完，舊的終端機和 VS Code 不會自己更新 → 全部關掉重開，`echo $RMW_IMPLEMENTATION` 確認是 `rmw_fastrtps_cpp`。混用時 RViz 會一直閃然後閃退。

以下 6-1 ～ 6-5 是 12/20 凌晨的測試紀錄，留著當教訓。

這一段是 12/20 凌晨卡最久的地方，**跟鏡頭和程式都無關**，是 WSL 的網路環境。照實記下來，下次接著查。

### 6-1 症狀

- 終端機 1 一直 ⑤（node 確實在送）
- 終端機 2 的 `hz` 沒數字、`ros2 topic list` 卡住、或說 `does not appear to be published yet`

### 6-2 用「最小測試」縮小範圍

不要一直拿鏡頭測，改用 ROS 內建的東西：

```bash
# 小訊息
ros2 run demo_nodes_cpp talker          # 視窗 A
ros2 topic hz /chatter                  # 視窗 B

# 大訊息（20 KB 字串，模擬一張影像）
ros2 topic pub -r 5 /big std_msgs/msg/String "{data: '$(head -c 20000 /dev/zero | tr '\0' x)'}"   # 視窗 A
ros2 topic hz /big                      # 視窗 B
```

12/20 的結果：

| 設定 | 小訊息 | 大訊息 | 備註 |
| --- | --- | --- | --- |
| CycloneDDS（`~/cyclonedds.xml`：只走 `lo`、關 multicast） | ✅ | ❌ | 平常示教器、MoveIt 用這個 |
| CycloneDDS + `MaxMessageSize 65500B`、`FragmentSize 60000B`、`SocketReceiveBufferSize 4MB` | — | ❌ | 無效，已還原 |
| Fast DDS（預設，SUBNET） | 有時 ✅ 有時 ❌ | 曾經 ✅（`/big` 5 Hz） | multicast 在 mirrored 下時好時壞 |
| Fast DDS + `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` | ❌ | — | 12/07 也試過，不行 |
| Fast DDS + Discovery Server | ❌ | — | |
| Fast DDS + Discovery Server + `fastdds_lo.xml` | 沒測 talker | `topic list --no-daemon` 只看到自己 | |
| 12/20 01:43 最後（設定未確認） | — | ✅ 14.4 Hz | 見 6-4 |
| **12/21 平常的 CycloneDDS，乾淨的新視窗** | — | ✅ **12.7 Hz** | **答案**，見 6-0 |

### 6-3 試過的東西怎麼做（重做用）

**Fast DDS 環境**（只對那個視窗有效，平常不要用）：

```bash
source ~/fastdds.sh      # 內容見 ws/camera/fastdds.sh
```

**Discovery Server**（另開一個視窗，開著不要動）：

```bash
source ~/fastdds.sh
fastdds discovery -i 0 -l 127.0.0.1 -p 11811
```

印出 `### Server is running ###`、`Server Addresses: UDPv4:[127.0.0.1]:11811` 就是起來了。

**`~/fastdds_lo.xml`**：UDP 只走 `127.0.0.1`（找人、小訊息）+ 共享記憶體（大資料），內容見 [`ws/camera/fastdds_lo.xml`](../../ws/camera/fastdds_lo.xml)。建檔用 `nano ~/fastdds_lo.xml` 貼上 → Ctrl+O → Enter → Ctrl+X。

**還原平常的 CycloneDDS**：

```bash
cp ~/cyclonedds.xml.bak ~/cyclonedds.xml
```

開新視窗、不要 source `fastdds.sh`，就是原本的設定。

### 6-4 最後通了，但不知道是哪一步 →（12/21 已確認，見 6-0）

12/20 01:43 終端機 2 收到 14.4 Hz，但當時開了很多視窗、改了很多次，**不確定是哪個設定讓它通的**。下次第一件事：

1. 看網路模式：
   ```bash
   wslinfo --networking-mode
   ```
2. 看 DDS 設定：
   ```bash
   echo "$RMW_IMPLEMENTATION | $FASTRTPS_DEFAULT_PROFILES_FILE | $ROS_DISCOVERY_SERVER | $CYCLONEDDS_URI"
   ```
3. 先用**平常的 CycloneDDS**（不 source `fastdds.sh`）跑第 5-4 節，看收不收得到
4. 收不到 → 開 Discovery Server，兩個視窗都 `source ~/fastdds.sh` 再跑一次
5. **能重現的那一種**，才寫成固定流程，並把這一節改成「已解」

還沒試、之後可以試的方向：

| 方向 | 做法 | 代價 |
| --- | --- | --- |
| 改回 NAT 網路模式 | `C:\Users\<帳號>\.wslconfig` 的 `networkingMode=mirrored` 改 `nat` → `wsl --shutdown` | 示教器自動連線會壞（ESP32 的廣播進不來），要改用 Windows port 轉發。12/20 找不到 `.wslconfig` 檔案，先用 `Get-ChildItem $env:USERPROFILE -Force -Filter "*wslconfig*"` 找 |
| 用影像的程式跟鏡頭 node 跑在同一個 process | ROS 2 component container（intra-process，不經過 DDS） | 程式要改寫成 component |

### 6-5 這一節學到的規則

- **改了 DDS 設定，每個視窗都要重新 source，daemon 一定要砍**：`pkill -9 -f _ros2_daemon`（`ros2 daemon stop` 卡住時也用這個）
- `ros2 topic list` 卡住 → 加 `--no-daemon`；需要多找一點時間 → `--spin-time 10`
- 殘留程式太多、整個怪怪的 → PowerShell `wsl --shutdown`（也會清掉 Fast DDS 的共享記憶體殘留 `/dev/shm/fastrtps_*`）
- 查某個正在跑的程式用的是什麼設定（不用停它）：
  ```bash
  pgrep -af esp32_cam
  tr '\0' '\n' < /proc/<PID>/environ | grep -E '^ROS_|^RMW'
  ```
- 不要在 VS Code 的終端機和 Ubuntu 視窗混著跑 ROS，環境容易不一致

---

## 7. 每次使用（固定流程）

0. 用平常的設定，兩個都是乾淨的新 Ubuntu 視窗，**不要** source `fastdds.sh`
1. 拔插 ESP32，等 5 秒（清掉舊串流連線）
2. 瀏覽器**不要**開 `:81/stream`
3. 查 IP（3-8 節），終端機 1：`ros2 run r005_apps esp32_cam --ros-args -p url:=http://192.168.1.<IP>:81/stream` → 看到 ⑤
4. 終端機 2：`ros2 topic hz /camera/image/compressed` → 有數字
5. `ros2 run rqt_image_view rqt_image_view` → 選 `/camera/image/compressed`

收不到 → 先 `pkill -9 -f _ros2_daemon`，還不行就 PowerShell `wsl --shutdown` 全部重開（第 6 節）；`No route to host` → IP 換了（3-8 節）。

---

## 8. 必須自己懂（口試會問）

| 觀念 | 用在哪 | 問自己 |
| --- | --- | --- |
| MJPEG 就是一張接一張的 JPEG | `reader()` 找 `FF D8`（開頭）和 `FF D9`（結尾） | 如果 JPEG 裡面剛好出現 `FF D9` 會怎樣？為什麼 `buf` 要設上限？ |
| 壓縮 vs 原始影像的大小 | 改送 `CompressedImage` | 320×240 彩色原始影像幾個 byte？（320×240×3 = 230,400）JPEG 才 6 KB，壓縮比多少？ |
| 生產者-消費者、只留最新一張 | 背景執行緒 + `lock` + 計時器 | 不用 `lock` 會發生什麼事？為什麼不用 queue 全部存下來？ |
| 頻寬估算 | curl 3 秒 503 KB | 503 KB / 3 s ≈ 168 KB/s，一張約 11 KB → 每秒幾張？跟 `hz` 對得起來嗎？ |
| DDS 兩件事：找人（discovery）+ 送資料 | 第 6 節 | 為什麼「看得到 topic」不代表「收得到資料」？ |
| 大訊息會被切片 | CycloneDDS 超過約 1.3 KB 就切 | 為什麼少一片整則訊息就收不到？共享記憶體為什麼能繞過這個問題？ |
| 一個伺服器同時只能服務一個串流 | 瀏覽器和 ROS 搶 | ESP32 的 web server 為什麼這樣設計？（記憶體、單一串流迴圈） |
| `camera_link` vs `camera_optical_link` | B 的 URDF、之後的 hand-eye 校正 | ROS 本體座標 X 前 Y 左 Z 上；影像座標 X 右 Y 下 Z 前。自己在紙上畫，證明 rpy = (−90°, 0, −90°) 剛好轉過去 |

---

## 9. B：Gazebo 分身鏡頭（還沒做）

Gazebo 是模擬世界，實體鏡頭的畫面放不進去；做法是在 Gazebo 的 r005 同一個位置裝一顆**虛擬鏡頭**，兩邊格式一樣，後面的程式換 topic 就能用。

| | 實體 | Gazebo 分身 |
| --- | --- | --- |
| topic | `/camera/image/compressed` | `/sim_camera/image` |
| 格式 | CompressedImage | Image（之後可轉壓縮） |

**URDF**（裝在最末端 link，名字照 r005 實際的改）：

```xml
<link name="camera_link"/>
<joint name="camera_joint" type="fixed">
  <parent link="link6"/>
  <child link="camera_link"/>
  <origin xyz="0.03 0 0.02" rpy="0 0 0"/>   <!-- 實機裝好再量 -->
</joint>

<link name="camera_optical_link"/>
<joint name="camera_optical_joint" type="fixed">
  <parent link="camera_link"/>
  <child link="camera_optical_link"/>
  <origin xyz="0 0 0" rpy="-1.5708 0 -1.5708"/>
</joint>
```

**Gazebo 規格**：

```xml
<gazebo reference="camera_link">
  <sensor name="ee_camera" type="camera">
    <update_rate>15</update_rate>
    <topic>sim_camera/image</topic>
    <gz_frame_id>camera_optical_link</gz_frame_id>
    <camera>
      <horizontal_fov>1.05</horizontal_fov>   <!-- OV3660 實際視角要自己量 -->
      <image><width>640</width><height>480</height><format>R8G8B8</format></image>
      <clip><near>0.05</near><far>5</far></clip>
    </camera>
  </sensor>
</gazebo>
```

**bridge**（launch 檔 `parameter_bridge` 加一行）：

```
/sim_camera/image@sensor_msgs/msg/Image[gz.msgs.Image
```

注意：world 要有 `gz-sim-sensors-system`（ogre2）；12/08 Gazebo GPU 掛過，相機會加重負擔，掛掉就先降到 320×240、10 Hz。

**量視角（自己動手）**：鏡頭正前方 d 公分放一把尺，看畫面寬度剛好拍到 w 公分 → `horizontal_fov = 2·atan(w / 2d)`。

過關條件：RViz 看 `/sim_camera/image`，手臂動畫面跟著轉。

---

## 10. 卡關紀錄

| 日期 | 問題 | 原因 | 解法 |
| --- | --- | --- | --- |
| 12/19 | 不知道 Gazebo 跟實體鏡頭要怎麼接 | 觀念：Gazebo 是模擬，實體畫面放不進去 | 實體 → ROS topic；Gazebo 另裝分身鏡頭，兩邊同格式 |
| 12/19 | SSID 填了 `xxx_5G` 那個 | ESP32-S3 只支援 2.4 GHz | 換成同一台路由器的 2.4 GHz 名稱 |
| 12/19 | 序列埠只印 `ESP-ROM:esp32s3-20210327` 一行 | 插原生 USB 孔，但 `USB CDC On Boot` 關著（log 裡 `-DARDUINO_USB_CDC_ON_BOOT=0`），`Serial` 跑去 UART0 腳位 | 工具選單 Enabled → **重新燒錄** |
| 12/19 | 板子沒有 RST 鍵 | — | 拔插 USB；`setup()` 加 `delay(3000)` 等序列埠接上；`loop()` 每 2 秒重複印 IP |
| 12/19 | 鏡頭程式序列埠一個字都沒有 | 不確定是序列埠還是程式卡住 | 燒最小 `hello` 程式切一半 → hello 有 → 序列埠 OK |
| 12/19 | Arduino IDE 關掉，範例沒存 | 範例開在暫存資料夾 | 程式已經在板子裡不受影響；重開範例、馬上另存新檔 |
| 12/19 | 擔心燒到示教器那塊 | 兩塊都是 ESP32-S3 | 只插一塊，看 COM 號碼出現 / 消失 |
| 12/19 | 控制台標題寫 OV3660 | 鏡頭不是原本以為的 OV2640 | 之後 Gazebo 視角照 OV3660 量 |
| 12/20 | `No executable found` | `esp32_cam.py` 沒建、`setup.py` 沒註冊 | 建檔 + 註冊 + build |
| 12/20 | `SyntaxError: ':' expected after dictionary key`（setup.py 第 29 行） | 新的那行寫在 `[ ]` 外面，被當成 dict 的 key | 兩行都包進 `'console_scripts': [ ... ]` |
| 12/20 | `ros2 run` 之後打的 `source`、`ros2 node list` 都沒反應 | `ros2 run` 佔住視窗，後面的字只是排隊 | 另開終端機 |
| 12/20 | 看到 node 沒印字以為卡住，按 Ctrl+C | 原本的版本正常運作時不印東西 | 加 ①～⑤ 狀態訊息；底下的 `KeyboardInterrupt` Traceback 不是錯誤 |
| 12/20 | 瀏覽器有畫面，node 讀不到 | 串流一次只給一個連線 | 關瀏覽器、拔插 ESP32 |
| 12/20 | `curl :81/stream` 收到 0 byte | ESP32 還掛著被砍掉的 node 的舊連線 | 拔插 ESP32 → curl 3 秒 503 KB |
| 12/20 | 舊版斷線訊息沒有原因 | 新版程式沒存進檔案（還是舊的） | `grep -c "①" 檔案` 確認；VS Code 分頁白點消失才是存好 |
| 12/20 | `<urlopen error [Errno 113] No route to host>`，瀏覽器也打不開 | 拔插後 DHCP 換了 IP | 序列埠 `loop()` 看新 IP；路由器 DHCP 保留 |
| 12/20 | node 收到第一張，瀏覽器卻沒畫面 | 正常：串流被 ROS 拿走 | 從 rqt 看 |
| 12/20 | `IndentationError: expected an indented block after function definition on line 59` | 只貼了 `publish()` 那段，縮排跑掉 | 整份檔案換掉；`python3 -m py_compile` 先檢查 |
| 12/20 | `ros2 topic list` 卡住、連 `/rosout` 都沒列 | ros2 daemon 卡死 | `pkill -9 -f _ros2_daemon`；指令加 `--no-daemon` |
| 12/20 | `ros2 daemon stop` 也卡住 | daemon 卡死時不會回應 stop | 同上，直接 `pkill -9` |
| 12/20 | node 有 ⑤，另一個終端機 `hz` 沒數字 | DDS 傳不了大訊息（CycloneDDS lo-only）/ Fast DDS discovery 找不到 | 見第 6 節，**還沒確認最後是哪個設定解的** |
| 12/20 | 改送 `Image` 原始影像（230 KB）| 太大 | 改送 `CompressedImage`（6 KB），node 不用解壓 |
| 12/20 | 改完 `.xml` 有些視窗收得到有些收不到 | 有的視窗沒重新 source、daemon 還是舊設定 | 每個視窗重新 `source ~/fastdds.sh` + 砍 daemon |
| 12/20 | 把表格裡的 `→` 也打進指令 | `→` 是文件的「接著打下一行」 | 一行一行打，不要打箭頭 |
| 12/21 | 又是 `No route to host` | 拔插後 IP 從 `.116` 變成 `.114` | 序列埠查新 IP；決定先不固定，每次查（3-8 節） |
| 12/21 | 確認 12/20 是哪個設定讓影像通的 | `wslinfo` 是 **nat**，不是 mirrored | 平常的 CycloneDDS 就收到 12.7 Hz → 12/20 是殘留程式和設定混亂（6-0 節） |

截圖：[57 控制台](<../screenshots/57_鏡頭_CameraWebServer控制台_OV3660.png>)、[58 node 有送但另一個終端機收不到](<../screenshots/58_鏡頭_卡關_node有送但另一個終端機收不到.png>)、[59 狀態訊息 ①～⑤](<../screenshots/59_鏡頭_esp32_cam狀態訊息1到5.png>)

---

## 11. 下一步

1. ✅ 確認哪個設定讓影像通的（12/21：平常的 CycloneDDS，見 6-0）
2. ✅ 測示教器（12/21）：NAT 連不上、mirrored 連得上；mirrored 下影像過不了 DDS → 12/21 晚上確定改用 **Fast DDS**（6-0-1）
2-1. ✅ 用 Fast DDS 重測（12/21）：`hz` 13.8 Hz、示教器相機頁 5 fps
3. （之後）固定 IP（3-8 節），12/21 先不做
4. 控制台改 VGA + Quality 10，`hz` 確認還有 10 Hz 以上
5. 示教器相機頁改訂閱 `/camera/image/compressed`（`pendant_bridge.py` 本來就要轉 JPEG 給 ESP32，改完反而省一次解壓再壓縮），注意示教器用 CycloneDDS，跟鏡頭的 DDS 要一致
6. B：Gazebo 分身鏡頭（第 9 節），順便自己推 optical frame 的 rpy、量 OV3660 視角
7. 接 VL53L5CX 8×8 測距（深度），跟鏡頭一起裝在末端
