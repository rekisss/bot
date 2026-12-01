# 14｜觸覺夾爪實機 + 模仿學習（專題主成果）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 13 夾力控制](13-grip-force.md) · [學習整理 §10 AI 路線](../notes.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：買真的手臂和壓力感測器，人遙控示範很多次讓 AI 學，比較「有觸覺」和「沒觸覺」的 AI 誰夾得比較好。
> - **為什麼要做**：這張比較表就是專題的主要成果。
> - **看不懂先複習**：[12.4 模仿學習 vs 強化學習](../basics.md#ch12)、[6 FSR](../basics.md#ch6)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件（＝專題成果）**：同一個任務，A 組「影像 + 關節角」vs B 組「影像 + 關節角 + 指尖壓力」，比較**成功率**和**捏壞率**，做成一張表。

**路線**：模仿學習打底（LeRobot ACT）→ 有餘力再 RL 微調。
**平台**：Hugging Face LeRobot + SO-101 手臂（現成、社群資料多），r005 之後再換上。
**觀測**：影像 + 關節角 + 指尖壓力（FSR）+ 夾爪伺服負載（baseline 力訊號）。

> ⚠️ LeRobot 更新很快，指令名稱以[官方文件](https://huggingface.co/docs/lerobot)當下的版本為準；這份只寫流程和不會變的部分。目前實體都還沒買，先把 10–13 在模擬做完。

---

## 採購清單

| 東西 | 數量 | 用途 |
| --- | --- | --- |
| SO-101 套件（leader + follower） | 1 組 | 遙控示範 + 執行 |
| FSR 402 | 2 | 指尖壓力 |
| Arduino Nano 或 ESP32 | 1 | 讀 FSR，USB 傳給電腦 |
| 10 kΩ 電阻 | 2 | 分壓 |
| TPU 或矽膠（3D 列印指墊） | — | 包住 FSR，讓力均勻 |
| USB 鏡頭 | 1–2 | 手腕 + 正面 |
| 砝碼（或裝水的瓶子 + 廚房秤） | 一組 | 校正 FSR |

---

## W1：FSR 接上 Arduino，做校正曲線

### 接線（每顆 FSR 一組）

```
5V ── FSR ──┬── A0（右手指用 A1）
            │
          10 kΩ
            │
           GND
```

ESP32 用 3.3V 和它的 ADC 腳位。

### Arduino 程式

```cpp
const int PIN_L = A0, PIN_R = A1;

void setup() { Serial.begin(115200); }

void loop() {
  Serial.print(millis());      Serial.print(',');
  Serial.print(analogRead(PIN_L)); Serial.print(',');
  Serial.println(analogRead(PIN_R));
  delay(10);                   // 約 100 Hz
}
```

Arduino IDE 的 Serial Plotter 先看：按壓時數字變大 ✅

### 讓 WSL 看到 USB（只做一次）

WSL2 預設看不到 USB 裝置。Windows PowerShell（系統管理員）：

```powershell
winget install usbipd
usbipd list                          # 找 Arduino 的 BUSID，例如 2-3
usbipd bind --busid 2-3
usbipd attach --wsl --busid 2-3      # 每次插拔後要再 attach
```

Ubuntu：`ls /dev/ttyUSB* /dev/ttyACM*` 看到裝置 ✅（權限不夠：`sudo usermod -aG dialout $USER` 後重開）

### 校正

放 0、100、200、500、1000 g，每個重量記 ADC 平均值，畫成曲線。

- FSR 是**非線性**、會**漂移**：只當「相對力」用，不要宣稱量到幾牛頓
- 固定安裝位置後才校正；換位置就要重做
- 訓練和執行用**同一顆**

✅ 有一張「重量 vs ADC」曲線，推甄和論文都用得到。📸 `14-1_FSR校正曲線.png`

---

## W2：指墊 + 觸覺接進 LeRobot

1. SolidWorks 畫指墊，3D 列印 TPU，FSR 夾在指墊和手指之間
2. SO-101 照官方文件：找 port → 校正 → **遙操作**（leader 動、follower 跟）
3. 觸覺接進 observation：讀 Arduino 的 serial，把左右 FSR 值**接在關節角後面**，一起當 `observation.state`

```python
# 概念：每個時間步
state = joint_positions + [fsr_left, fsr_right]     # 6 + 2 維
```

做法是寫一個繼承 SO-101 follower 的 robot class，`get_observation()` 多讀 serial。⚠️ 類別名稱看當下 LeRobot 版本。

**最重要**：觸覺和影像的**時間戳要對齊**（Arduino 的 `millis()` vs 電腦時間），差太多模型學不到因果。

✅ 遙操作時，錄下來的資料裡看得到 FSR 跟著夾放變化。

---

## W3：錄示範資料

三種物體，每種約 50 次：

| 物體 | 為什麼選它 |
| --- | --- |
| 螺絲 | 小、硬，要夾準 |
| 海綿 | 軟，夾太大力會變形 |
| 紙杯 | 易碎，夾太大力會捏扁 → **最能看出觸覺的價值** |

- 每次物體位置稍微換一下
- 失敗的示範刪掉，不要讓模型學壞習慣
- 錄的時候順便記一欄「有沒有捏壞」

---

## W4：訓練 A 組（無觸覺 baseline）

用 LeRobot 訓練 ACT，**state 只放關節角**（把 FSR 那兩維拿掉）。RTX 5060 Ti 可以跑。

評估：每種物體跑 20 次，記成功率、捏壞率。

---

## W5：訓練 B 組（加觸覺）並比較（過關）

同樣資料、同樣參數，只差 state 多了 FSR 兩維。一樣每種物體 20 次。

| 物體 | A 成功率 | B 成功率 | A 捏壞率 | B 捏壞率 |
| --- | --- | --- | --- | --- |
| 螺絲 | | | — | — |
| 海綿 | | | | |
| 紙杯 | | | | |

✅ **過關**：這張表填滿就是專題成果。結果不管好壞都能寫：觸覺沒幫助也是發現，要分析原因（FSR 太吵？資料太少？時間沒對齊？）。

---

## W6（加分）：RL 微調

二選一：

- **實機**：只學「夾爪力道」一個變數，reward = 夾住且 FSR 在範圍內
- **模擬**：Isaac Lab 做夾爪模擬，加 domain randomization（雜訊、摩擦），再看能不能搬回實機

---

## 之後：換回 r005

1. r005 設計夾爪、裝 FSR
2. 照 13 的 PI 控制，用真的 FSR 讀值
3. hand-eye 校正（鏡頭座標對到手臂座標）：[MoveIt Hand-Eye Calibration](https://moveit.picknik.ai/main/doc/examples/hand_eye_calibration/hand_eye_calibration_tutorial.html)
4. 12 的辨識 + 11 的避障 + 這步的觸覺 → 完整專題流程

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| （做的時候遇到就補上） | | |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 13 夾力控制](13-grip-force.md) · [學習整理 §10 AI 路線](../notes.md) · [指令網站](https://rekisss.github.io/bot/)
