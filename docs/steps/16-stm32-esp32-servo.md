# 16｜實體控制板：ESP32-S3 × STM32 × 舵機（延伸）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 15 示教器](15-teach-pendant.md) · [17 手機遙控器 →](17-phone-teleop.md) · [STM32 + micro-ROS 路線](../project/STM32_microROS入門.md) · [學習歷程](../portfolio.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**：之前手臂都在電腦裡動，這一步第一次讓**真的馬達**動起來。轉一顆旋鈕 → ESP32 讀到轉了幾格 → 用兩條線告訴 STM32 → STM32 檢查角度安不安全，再轉舵機。這就是示教器「點動（jog）」的最小版本。跟主線 10–14 平行。

建立：2026-12-18　｜　程式：[`ws/control/`](../../ws/control/)（電腦上在 `桌面\專題\control\`）

```
旋鈕 KY-040 ──▶ ESP32-S3 ──UART「S95」──▶ STM32（NUCLEO-F446RE）──脈波──▶ SG90
                         ◀──「OK S95」───   檢查 30～150°、算脈寬
```

## 進度

| 步驟 | 內容 | 狀態 |
| --- | --- | --- |
| 1 | ESP32 自己講自己聽 | ✅ 12/17 |
| 2 | ESP32 ↔ STM32 雙向通訊（LED） | ✅ 12/17 |
| 3 | STM32 轉 SG90（45／90／135°） | ✅ 12/18 |
| 4 | ESP32 送角度，STM32 轉舵機；超出範圍會擋下 | ✅ 12/18 |
| 5 | 旋鈕控制角度 | ✅ 12/18 舵機跟著旋鈕轉，按下回 90° |
| 6 | 限制速度，走得平順 | ✅ 12/18 90° → 150° 碼表量到約 1 秒，跟計算一致 |

---

## 零件

| 東西 | 備註 |
| --- | --- |
| NUCLEO-F446RE | 內建燒錄器，USB 是 Mini-B |
| ESP32-S3-N16R8 | 用備用那塊，示教器那塊不要拆 |
| SG90 舵機 | 180° |
| KY-040 旋鈕模組 | 板子上已有上拉電阻 |
| 5V 3A 變壓器 + DC 母頭 | 舵機專用電源 |
| 麵包板、杜邦線、三用電錶 | |

## 接線

**GND 全部相通**：ESP32、NUCLEO、外部 5V 的 −、舵機棕線、旋鈕 GND，都接到麵包板藍色 − 軌的同一半邊。

| 從 | 到 |
| --- | --- |
| ESP32 GPIO 4（TX） | NUCLEO D2（PA10，RX） |
| ESP32 GPIO 5（RX） | NUCLEO D8（PA9，TX） |
| 舵機橘線 | NUCLEO D12（PA6） |
| 舵機紅線 | 外部 5V 的 ＋ |
| 旋鈕 CLK／DT／SW | ESP32 GPIO 6／13／14 |
| 旋鈕 + | ESP32 **3V3** |

⚠️ 三個不能接錯：

1. 外部 5V 的 ＋ **只接舵機紅線**，不碰任何一塊板子
2. 旋鈕的 + 接 **3V3**，不是 5V（ESP32 的腳不耐 5V）
3. 兩塊板子各吃自己的 USB，5V、3V3 不要互接

**上電順序**：兩條 USB → 確認序列埠正常 → 最後才插外部 5V。收工反過來，先拔外部 5V。

## Arduino IDE 設定

1. 檔案 → 偏好設定 → 額外的開發板管理員網址，ESP32 那行下面多加一行：

```
https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
```

2. 開發板管理員搜尋 `STM32`，安裝 **STM32 MCU based boards**
3. 上傳前看檔名開頭：

| 檔名 | 開發板 | 其他 |
| --- | --- | --- |
| `nucleo_…` | Nucleo-64 | Board part number 選 **Nucleo F446RE**、Upload method 選 Mass Storage |
| `esp32_…`、`knob_…` | ESP32S3 Dev Module | 上傳前先關 Serial Monitor |

NUCLEO 編譯完看輸出第一行：有 `pnum=NUCLEO_F446RE` 才算選對。

---

## 步驟

### 1. ESP32 自己講自己聽

GPIO 4 和 5 用一條線短接，先不接 STM32。燒 `esp32_uart_test`。

✅ `send: L1` 後面出現 `recv: L1`。

### 2. 兩塊板子互通

NUCLEO 燒 `nucleo_uart_test`，按黑色 RESET，綠燈快閃 10 下就是有燒進去。拔掉短接線，接上 D2、D8、GND。

✅ `recv: OK L1`，綠燈每秒切換一次。

### 3. STM32 轉舵機

燒 `nucleo_servo_test`。先看到序列埠在印數字，再插外部 5V。

✅ 舵機輪流轉到三個位置，序列埠印出 1000、1500、2000。

### 4. ESP32 送角度

NUCLEO 燒 `nucleo_servo_uart`，ESP32 燒 `esp32_servo_uart`。在 Serial Monitor 打角度（New Line、115200）。

| 輸入 | 12/18 實際回覆 |
| --- | --- |
| `90` | `OK S90 1500us` |
| `150` | `OK S150 2166us` |
| `200` | `ERR range`，被擋下來 |

### 5. 旋鈕

ESP32 燒 `esp32_knob_servo`。轉一格 5°，按下回 90°。

✅ 看到 `send: S95`、`recv: OK S95 …`，舵機跟著轉。

沒反應就先燒 `knob_pin_test`，轉旋鈕看哪幾支腳有變化。12/18 實測的正常順序：

```
GPIO 6 = 0
GPIO 13 = 0
GPIO 6 = 1
GPIO 13 = 1
```

### 6. 限制速度

NUCLEO 燒 `nucleo_servo_smooth`。每 20 ms 最多走 60 × 0.02 = 1.2°，所以 90° → 150° 要 1 秒。

✅ 很快轉旋鈕，舵機用固定速度走過去，不會衝。12/18 實測約 1 秒，跟計算一致。

---

## 🧠 必須自己懂（口試會問）

| 問題 | 答案 |
| --- | --- |
| 角度怎麼變成脈寬？ | 線性內插：脈寬 = 0.5 + 2 × (deg ÷ 180) ms。45° = 1、90° = 1.5、135° = 2 |
| 為什麼 TX 要接對方的 RX？ | 一個說、一個聽。TX 對 TX 是兩個輸出互頂，沒有人在聽 |
| 為什麼 GND 要相通？ | 電壓是兩點的差，沒有共同基準，對方讀不出 0 和 1 |
| 舵機為什麼不吃板子的電？ | 啟動電流大，會把板子電壓拉低，造成重開機 |
| 旋鈕怎麼分辨左右轉？ | CLK 和 DT 誰先變（正交編碼），真的馬達編碼器也一樣 |
| 安全限制為什麼放在 STM32？ | 它最靠近馬達，前面誰送錯它都要守得住 |
| 收到 `OK` 代表轉到了嗎？ | 不代表。SG90 不回報位置，是開迴路；有編碼器才能閉迴路 |

## CubeMX／CubeIDE 版（12/18）

Arduino 版會動之後，改用 ST 官方工具自己設定計時器。專案在 Windows `C:\stm32\f446_blink`（workspace `C:\stm32\ws`），用 **Board Selector** 選 NUCLEO-F446RE 建立。

| 小關 | 設定 | 結果 |
| --- | --- | --- |
| S1 閃燈 + printf | `BSP_LED_Init(LED2)`、`BSP_LED_Toggle(LED2)`；USART2 要自己開；`__io_putchar` 把 printf 導到 `huart2`（COM7） | ✅ |
| S2 硬體 PWM 轉舵機 | TIM3_CH1 在 **PA6（D12）**，PSC 89、ARR 19999 → 50 Hz；CCR 1000／1500／2000 = 1／1.5／2 ms；要呼叫 `HAL_TIM_PWM_Start` | ✅ 舵機照 CCR 轉 |
| S4 1 kHz 迴圈 | TIM7 PSC 89、ARR 999 → 1000 Hz；開 NVIC 中斷，`HAL_TIM_Base_Start_IT`；callback 裡只做 `tick_count++`（`volatile`） | ✅ 實測每秒 1000 次 |

計時器頻率（APB1 timer clock 90 MHz）：

```
更新頻率 = 90 MHz ÷ (PSC + 1) ÷ (ARR + 1)
50 Hz   = 90,000,000 ÷ 90 ÷ 20,000      → PSC 89、ARR 19999
1000 Hz = 90,000,000 ÷ 90 ÷ 1,000       → PSC 89、ARR 999
```

自己的程式只能寫在 `/* USER CODE BEGIN */` 和 `END` 之間，不然重新產生程式碼時會被蓋掉。

## 卡關紀錄

| 日期 | 症狀 | 原因 | 解法 |
| --- | --- | --- | --- |
| 12/17 | `Could not open COM6 … PermissionError` | 序列埠被別的程式佔住 | 上傳前關 Serial Monitor 和其他會用序列埠的程式，拔插 USB |
| 12/17 | NUCLEO 編譯成功但綠燈一直閃 | 編譯不等於燒錄，板子裡還是舊程式 | 按 Upload，或把 `.bin` 拖進 NUCLEO 的磁碟 |
| 12/17 | 編譯出來不能用；`"NOD_C031C6" not found` | Board part number 停在預設的 C031C6 | 選 Nucleo F446RE；從 ESP32 切回來時要再選一次 |
| 12/17 | `no matching function … HardwareSerial(int, int)` | STM32 套件 3.1.0 的寫法不同 | 改用 `Uart esp(PA10, PA9);` |
| 12/18 | `'Uart' does not name a type` | NUCLEO 的程式用 ESP32 的板子編譯 | 開發板換成 Nucleo-64 |
| 12/18 | 第一筆回覆是 `ERR cmd` 或亂碼 | 剛通電時訊號線不穩 | 後面正常就不用管 |
| 12/18 | 轉旋鈕沒有 `S95`，只有 DT 在變 | CLK 的訊號沒進到 GPIO 6（線或插孔，沒確認是哪一個） | 線頭碰 GND 逐條測，全部重接後正常 |
| 12/18 | CubeIDE：`LD2_GPIO_Port` undeclared | 用 MCU Selector 建專案，沒有板子的腳位名稱 | 用 Board Selector 重建，改用 `BSP_LED_Init(LED2)` |
| 12/18 | 沒有 `usart.c`，printf 沒地方去 | Board Selector 沒自動開 USART2 | CubeMX 把 USART2 設成 Asynchronous，重新產生 |
| 12/18 | 燒錄前跳 ST-LINK 韌體更新 | 板子上的 ST-LINK 韌體太舊 | Open in update mode → Upgrade |
| 12/18 | 舵機不動，D12 量不到變化 | TIM3_CH1 被放在 PC6，不是 PA6 | CubeMX 把 PC6 清掉、PA6 設 TIM3_CH1；`tim.c` 的 `HAL_TIM_MspPostInit` 確認是 GPIOA |
| 12/18 | `expected declaration ... at end of input`、`In function '__io_putchar'` | 少了一個 `}`，後面的程式被吃進函式裡 | 整段 USER CODE 重貼，對好大括號 |
| 12/18 | 1 kHz 迴圈印出 15 Hz | ARR 還是預設 65535（90 MHz ÷ 90 ÷ 65536 ≈ 15） | ARR 改 999 |

## 下一步

1. 錄「手轉旋鈕、舵機跟著動」的影片，補進學習歷程
2. ~~裝 CubeMX，用硬體計時器自己產生 PWM~~ ✅ 12/18（S1、S2、S4）；S3 要等 FSR 402
3. 把旋鈕搬到示教器，點動 Gazebo 裡的 r005
4. micro-ROS：讓 STM32 變成 ROS 2 node

⚠️ STM32 的 Servo 程式庫會用掉 TIM7，之後做 1 kHz 迴圈不要混在同一支程式。急停也不能靠 UART，要用硬體直接切電源。
