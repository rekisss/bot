# STM32 + micro-ROS 入門路線

最後更新：2026-12-05

## 💡 白話版

- **Jetson／電腦 = 大腦**：看（鏡頭）、想（YOLO、MoveIt）
- **STM32 = 小腦 + 脊髓**：每 1 ms 準時發 PWM 給舵機、讀壓力、跑 PID
- **micro-ROS = 翻譯官**：讓 STM32 變成一個 ROS 2 node，大腦用 topic 跟它講話，不用自己發明通訊格式
- 為什麼不全部交給 Jetson：Linux 會「忙別的事」，晚幾毫秒才回應；STM32 只做一件事，時間準

```
[Jetson / PC：ROS 2 Jazzy]
   │  /joint_cmd（目標角度）  ↓
   │  /joint_state、/fsr（回傳）↑
[micro-ROS Agent]  ←USB 串列→  [STM32：micro-ROS node]
                                   ├─ TIM PWM → 6 顆舵機
                                   ├─ ADC → FSR 402 × 2
                                   └─ PID 夾力迴圈（1 kHz）
```

## 板子

| 選擇 | 價格（參考） | 為什麼 |
| --- | --- | --- |
| **NUCLEO-F446RE（推薦）** | 約 NT$550–620 | Cortex-M4F 180 MHz、內建 ST-LINK（不用另買燒錄器）、micro-ROS 社群範例最多 |
| NUCLEO-F446ZE | 約 NT$920–960 | 同顆晶片但腳位更多，要接很多東西才需要 |

另外準備：麵包板、杜邦線、LED、1 顆 SG90 小舵機、1 顆 FSR 402 + 10 kΩ 電阻、**舵機用獨立 5V 電源**（不要從 Nucleo 取電）。

## 路線（每週 6–10 小時，約 5–6 週）

每步都有「過關條件」，自己跑出來才算。🧠 = 必須自己懂、不能交給 AI 的部分。

| # | 做什麼 | 過關條件 | 時間 |
| --- | --- | --- | --- |
| S1 | STM32CubeIDE 開發環境、點 LED、UART 印字 | LED 每 0.5 秒閃一次，序列埠看到 `hello` | 2–3 天 |
| S2 | 計時器 PWM 控舵機 | 1 顆 SG90 照指令轉到 0°／90°／180° | 3–4 天 |
| S3 | ADC 讀 FSR + 濾波 | 手壓 FSR，數值平滑變化；畫出校正曲線 | 3–4 天 |
| S4 | 計時器中斷跑固定頻率迴圈 | 用示波器或 GPIO 翻轉量到迴圈真的是 1 kHz | 2–3 天 |
| S5 | micro-ROS 接上 ROS 2 Jazzy | 電腦 `ros2 topic list` 看到 STM32 發的 topic | 1 週 |
| S6 | 用 topic 控舵機 + 回傳 FSR | `ros2 topic pub` 讓舵機轉，`ros2 topic echo /fsr` 看到壓力 | 1 週 |
| S7 | 接進 ros2_control 硬體介面 | Gazebo 換成 STM32，MoveIt 下指令實體舵機會動 | 1–2 週 |

### S2 🧠 PWM 要自己算

舵機要 50 Hz（週期 20 ms），脈寬 0.5–2.5 ms 對應 0–180°。

- 自己算：Prescaler 和 ARR 要設多少，計時器才會是 50 Hz？
- 自己算：90° 時 CCR 要設多少？
- 預測實驗：把 CCR 設到超出 2.5 ms 會怎樣？先猜再試（小心舵機卡死發燙，試一下就關）

### S3 🧠 雜訊與分壓

- 自己推：FSR 和 10 kΩ 分壓，壓越大電壓會變大還是變小？
- FSR 只當「相對力」用，不要當成精準的牛頓值
- 預測實驗：不加濾波 vs 移動平均 10 點，數值跳動差多少？

### S4 🧠 為什麼要固定頻率

PID 的 I 和 D 都跟 dt 有關，迴圈時間忽快忽慢，控制就會抖。這是控制理論的核心，要自己懂。

### S5 micro-ROS 安裝重點

1. CubeMX 開 FreeRTOS，Task stack 給大一點（micro-ROS 很吃記憶體，給 3000 words 起跳）
2. UART 開 DMA（官方範例用 `dma_transport.c`）
3. 在專案資料夾 clone `micro_ros_stm32cubemx_utils`，切到 `jazzy` 分支
4. 用 Docker 產生靜態函式庫：`docker pull microros/micro_ros_static_library_builder:jazzy`
5. 電腦端跑 Agent：

```bash
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -b 115200
```

⚠️ **WSL2 坑**：WSL2 預設看不到 USB 裝置。要在 Windows 裝 `usbipd-win`，用 `usbipd attach --wsl --busid <編號>` 把 ST-LINK 的虛擬 COM port 接進 WSL，Ubuntu 裡才會出現 `/dev/ttyACM0`。

## 常見坑

| 症狀 | 通常原因 | 解法 |
| --- | --- | --- |
| 舵機一動 STM32 就重開 | 舵機跟板子共用電源，電流突波拉低電壓 | 舵機獨立 5V 供電，**GND 要共地** |
| 舵機抖個不停 | PWM 頻率或脈寬算錯、電源不夠 | 重算 S2；量電源電壓 |
| Agent 一直等不到連線 | WSL 沒接到 USB、鮑率不一致、板子沒重開 | `ls /dev/ttyACM*`；兩端鮑率一致；按 Nucleo 的 RESET |
| 編譯出現 `__sync_synchronize` 未定義 | 用 PlatformIO 等非官方流程，連結設定不同 | 先照官方 STM32CubeIDE 流程跑通 |
| 跑一陣子就當機 | FreeRTOS stack／heap 不夠 | CubeMX 加大 Task stack 和 heap |

## 參考

- [micro_ros_stm32cubemx_utils（jazzy 分支）](https://github.com/micro-ROS/micro_ros_stm32cubemx_utils/tree/jazzy)
- [NUCLEO-F446RE 官方頁](https://www.st.com/en/evaluation-tools/nucleo-f446re.html)
- [usbipd-win（WSL 接 USB）](https://github.com/dorssel/usbipd-win)
