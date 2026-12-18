# 17｜手機當夾爪遙控器（延伸）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 16 實體控制板](16-stm32-esp32-servo.md) · [學習歷程](../portfolio.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**：手機裡本來就有陀螺儀、加速度計、磁力計，系統已經幫你融合成「手機現在朝哪、斜幾度」（四元數）。用 app 把它從 Wi-Fi 丟到電腦，電腦再換算成夾爪的目標姿態，交給 MoveIt。等於免費拿到一支「拿在手上轉，夾爪就跟著轉」的遙控器，之後拿來錄 LeRobot 模仿學習的示範資料。跟主線 10–14 平行。

建立：2026-12-18　｜　程式：[`ws/phone/`](../../ws/phone/)（電腦上在 WSL `~/phone/`）

```
iPhone（ZIG SIM）──UDP JSON 30 Hz──▶ WSL Python ──歸零 r = q0⁻¹ ⊗ q──▶ TF world→phone（RViz）
                                                                  └──▶（之後）tool0 目標 → MoveIt → r005
```

## 進度

| 小步驟 | 狀態 |
| --- | --- |
| ① 找能送四元數的 app | ✅ 12/18：免費版 ZIG SIM，UDP + JSON |
| ② 電腦收資料 | ✅ 12/18：約 33 筆/秒，數值穩；平放轉 90° 實測約 94° |
| ③ 歸零（自己推四元數） | ✅ 12/18：推出 r = q0⁻¹ ⊗ q，RViz 驗證斜拿約 57° 歸零後兩組軸對齊 |
| ④ 接 r005：夾爪跟著手機轉 | ⬜ 下一步：g = g0 ⊗ r，加軸對應、致能鍵、限速、範圍限制 |
| ⑤ 加位置和縮放 | ⬜ 位置要 ARKit（付費的 ZIG SIM PRO）或鏡頭追蹤 |

## ① 手機：ZIG SIM 設定

App Store 搜尋 ZIG SIM（免費）。手機和電腦連同一個 Wi-Fi。

| 項目 | 設成 |
| --- | --- |
| Protocol | UDP |
| IP address | 電腦 IP（WSL 用 mirrored 網路，`hostname -I` 看到的 192.168.x.x） |
| Port | 50000 |
| Message format | JSON |
| Message rate | 30 |
| Sensor | 打開 **Quaternion**（沒開的話 `sensordata` 是空的） |

## ② 電腦收資料

```bash
python3 ~/phone/phone_udp_test.py
```

成功的樣子：

```
收到來自 ('192.168.1.121', 62952)
第一筆原始資料：
{"device":{...},"sensordata":{"quaternion":{"y":0,"x":0,"z":0,"w":0}},"timestamp":"..."}
33 筆/秒  quaternion = {'y': -0.0124, 'z': -0.00003, 'x': -0.0018, 'w': 0.9999}
```

手機平放不動時 **w ≈ 1**：(0, 0, 0, 1) 代表沒有旋轉。

### 對答案：平放原地轉 90°

| 數字 | 理論值 | 實測 |
| --- | --- | --- |
| w | cos 45° ≈ 0.707 | 0.680 |
| z | ±0.707 | -0.732 |
| x、y | 0 | 約 0.02 |

反算 2 × arccos(0.680) ≈ 94°。四元數存的是**半角**：w = cos(θ/2)，轉軸那一項 = sin(θ/2)。只有 z 變大，表示繞垂直桌面的軸轉。

## RViz 看手機姿態

分頁一：

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/phone/phone_tf_zero.py      # 或 phone_tf.py（不歸零的絕對姿態）
```

分頁二：

```bash
source /opt/ros/jazzy/setup.bash
rviz2
```

Fixed Frame 打 `world` → Add → TF → 右邊 Distance 改 1.5。`phone` 浮在 `world` 上方 0.3 m。

檢查有沒有在送：

```bash
ros2 run tf2_ros tf2_echo world phone
```

## ③ 歸零

按下歸零的那一刻，手機怎麼拿都當成起點，之後只看「從起點轉了多少」。

```
q = q0 ⊗ r            先在歸零時手機的軸上轉 r，結果是現在的 q
q0⁻¹ ⊗ q = q0⁻¹ ⊗ q0 ⊗ r = r
r = q0⁻¹ ⊗ q          程式：r = mul(inv(q0), q)
```

- 單位四元數的逆 = 共軛 `(-x, -y, -z, w)`，就像一般數字的倒數
- 四元數乘法**有順序**：q0 在 r 的左邊，q0⁻¹ 也要乘在左邊才消得掉
- 另一種 `r = q ⊗ q0⁻¹` 是用世界的軸算，還沒比較，接手臂時再試哪個順手

驗證：手機斜拿不動再啟動程式（q0 的 w 明顯小於 1，例如 0.88 約 57°），RViz 上下兩組軸要對齊；轉手機，上面那組跟著轉。

## ④ 接 r005 前要想好的（下一步）

- **軸對應**：手機的 x、y、z 不等於 `tool0` 的 x、y、z，中間要一個固定的對應。🧠 先在 RViz 看 `tool0` 三根軸朝哪，再決定手機怎麼拿
- 夾爪目標：`g = g0 ⊗ r`，g0 是歸零時夾爪的姿態
- **致能鍵**（按住才同步）、**限速**、**範圍限制**：放下手機、手抖、轉到做不到的角度時，手臂都不能亂動
- 歸零鍵、致能鍵之後放在手機螢幕上（ZIG SIM 的觸控資料）

## 🧠 要自己懂的

| 問題 | 答案方向 |
| --- | --- |
| 為什麼平放時 w ≈ 1？ | w = cos(θ/2)，沒轉 θ = 0，cos 0 = 1 |
| 轉 90° 時 w 為什麼是 0.707 不是 0？ | 四元數用半角，cos 45° = 0.707 |
| 歸零的式子怎麼來？ | q = q0 ⊗ r，兩邊左乘 q0⁻¹ |
| 為什麼第一筆要丟掉？ | 全 0 不是合法的四元數，長度要是 1 |

## 卡關紀錄

| 日期 | 症狀 | 原因 | 解法 |
| --- | --- | --- | --- |
| 12/18 | 每秒 33 筆，但 `quaternion = None` | ZIG SIM 沒打開 Quaternion，`sensordata` 是空的 | 感測器清單打開 Quaternion |
| 12/18 | 第一筆是 x=y=z=w=0 | app 剛開始還沒有資料 | 長度小於 0.5 就丟掉 |
| 12/18 | `r = ???` 執行時 `SyntaxError` | 範本那行還沒填 | nano 打開，把式子填進去 |
| 12/18 | 把 `mul(inv(q0), q)` 打進終端機出現 bash syntax error | 那是 Python，要寫進檔案，不是打在 bash | 不用理，改檔案就好 |
| 12/18 | 手機沒動，RViz 的 `phone` 卻是歪的；`tf2_echo` 說 `"world" ... frame does not exist` | 手機停止傳送（螢幕鎖了或 ZIG SIM 跑到背景），RViz 停在最後一個舊畫面 | ZIG SIM 保持在前景，三個分頁都重開 |
