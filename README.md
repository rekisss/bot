# 機械手臂專題

> **👉 從這裡開始**
> - **完全不懂 / 觀念忘了** → [從零看懂](docs/basics.md)：用比喻和圖從頭解釋，附名詞字典和自我測驗
> - **要動手做** → [總操作手冊](docs/guide.md)：現在在哪一步、下一步做什麼、卡住怎麼辦


ROS 2 Jazzy / Gazebo Harmonic / MoveIt 專題的複習網站：

- **指令**：照「要做什麼」分類，外加 Windows ↔ WSL 搬檔案的方法
- **程式架構**：工作區和套件的資料夾結構、launch 啟動流程、訊息怎麼流
- **每個檔案在做什麼**：xacro、.gazebo、控制器 yaml、bridge、launch、Python node 的原理和常改的地方
- **複製模組**：新增關節、感測器、相機、launch node、Python node 的範本

**網站**：https://rekisss.github.io/bot/

> 要開模擬？網站最上面的 **⭐ 快速啟動** 有：r005_arm 雙臂 Gazebo、RViz 看模型、教材手臂 MoveIt 一鍵啟動、小車、清殭屍 Gazebo；下面接著是「重要檔案在哪」和「開之前要注意」。

## 專題文件

| 文件 | 內容 |
| --- | --- |
| **[從零看懂](docs/basics.md)** | **複習入口**：整個專題的大圖、每個名詞的生活比喻、名詞小字典、21 題自我測驗 |
| **[總操作手冊](docs/guide.md)** | **入口**：全部路線 01–14、每天開工收工流程、萬用急救、出問題後怎麼更新步驟 |
| [學習整理](docs/notes.md) | ROS 2、URDF/TF、Gazebo 感測器、ros2_control、逆運動學、MoveIt、CAD 轉 URDF、AI 訓練路線、除錯方法的觀念筆記 |
| [學習歷程](docs/portfolio.md) | 從環境建置到 pick & place、r005 接 MoveIt、示教器的時間軸、遇到的困難、反思與能力成長 |
| [詳細步驟（01～14）](docs/steps/) | 01–09 已完成、可照著重做；10–14 是接下來要做的（r005 MoveIt、避障、辨識、夾力、觸覺 AI） |
| [ESP32-S3 腳位圖解](https://rekisss.github.io/bot/docs/esp32-pinout.html) | 44 支腳的互動圖：哪支能接、哪支不能碰、要接什麼用哪支、做示教器時踩過的雷 |
| [15 示教器（延伸）](docs/steps/15-teach-pendant.md) | ESP32-S3 觸控小螢幕用 Wi-Fi 接 ROS 2：3D 手臂、關節、相機、從螢幕叫 MoveIt 規劃與執行 |
| [16 實體控制板（延伸）](docs/steps/16-stm32-esp32-servo.md) | ESP32-S3 和 STM32 用 UART 溝通，控制真的舵機；接線、程式、卡關紀錄 |
| [Claude Project 文件](docs/project/) | 進度看板、ROS 2 學習手冊、複習紀錄、示教器手冊、STM32 路線、關節角度解讀、截圖步驟 |
| [程式備份 ws/](ws/) | 電腦上 `~/ros2_ws/src` 自己寫的程式，用 `tools/sync.sh` 一鍵同步 |
| [兩桿 IK 與動畫](ik/) | 11/30：IK 的 Python 驗證、多組解選擇、動畫 GIF、卡關紀錄 |
| [專題論文（期中草稿）](docs/thesis.md) | 摘要、系統架構、研究方法、目前實驗結果、討論與未來工作 |

## 怎麼改內容

所有內容都在 `index.html` 裡 `<script type="application/json" id="data">` 那一段，一張卡片長這樣：

```json
{
  "id": "c99",
  "where": "term",
  "title": "卡片標題",
  "desc": "說明文字",
  "blocks": [{ "label": "終端機 1", "code": "ros2 launch ..." }],
  "note": "提醒"
}
```

每個分類還有 `group`（目錄分組：指令／程式架構／複製模組）。`where` 可以填：`term`（Ubuntu 終端機）、`ps`（PowerShell）、`exp`（Windows 檔案總管）、`file`（VS Code 檔案）、`none`（不用指令）。

改法二選一：

1. **GitHub 網頁上改**：點 `index.html` → 右上角鉛筆 → 改完按 Commit changes，一兩分鐘後網站就更新。
2. **叫 Claude 改**：跟 Claude 說要改什麼，它會直接改好推上來。

> 注意：JSON 裡的 `<` 要寫成 `<`，雙引號要寫成 `\"`。
