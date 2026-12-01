# 兩桿手臂 IK 與動畫（2026-11-30）

> 🧭 [總操作手冊](../docs/guide.md) · [06 逆運動學步驟](../docs/steps/06-inverse-kinematics.md) · [學習整理 §6 IK](../docs/notes.md) · [指令網站](https://rekisss.github.io/bot/)

MOGI Week 9-10 Session 4 逆運動學的前置練習。先手算兩桿平面手臂的 IK，再用 Python 驗證，最後做成動畫。

![IK 動畫](ik_full.gif)

紅星是目標 (1, 1)，藍色手臂從目前姿勢轉到選出的解，灰色虛線是沒被選到的另一組解。

## 檔案

| 檔案 | 內容 |
| --- | --- |
| `ik_2link.py` | FK、IK、`pick_closest` 選解，印出驗證結果 |
| `ik_anim.py` | 第一版動畫程式，輸出 `ik_anim.gif` |
| `ik_full.py` | 每段都有註解的詳細版，設定集中在最上面，輸出 `ik_full.gif` |

## 重跑

```bash
sudo apt install python3-matplotlib python3-pil
python3 ik_2link.py
python3 ik_full.py
explorer.exe .     # 在 Windows 檔案總管打開目前資料夾，看 GIF
```

## 原理

兩桿長度 L1、L2，目標 (x, y)：

```
FK：x = L1·cos(q1) + L2·cos(q1+q2)
    y = L1·sin(q1) + L2·sin(q1+q2)

IK：c2 = (x² + y² − L1² − L2²) / (2·L1·L2)     ← 餘弦定理
    q2 = ±acos(c2)                               ← 正負號 = 手肘朝哪邊（兩組解）
    q1 = atan2(y, x) − atan2(L2·sin(q2), L1 + L2·cos(q2))
```

- `abs(c2) > 1`：目標離基座超過 L1+L2，**搆不到**，IK 回傳 `None`
- `c2 = 1`：手臂完全伸直，兩組解合成一組
- 驗證方法：把 IK 算出的角度丟回 FK，要回到原目標

### 兩組解要選哪一組

`pick_closest` 用「關節角差的平方和」當距離，選離目前姿勢最近的那組，也就是轉最少的那組：

```python
dist = (q1 − q1_now)² + (q2 − q2_now)²
```

目標 (1, 1) 的兩組解是 (0°, 90°) 和 (90°, −90°)：

| 目前姿勢 current (q1, q2) | 到解 A 的距離² | 到解 B 的距離² | 選到 |
| --- | --- | --- | --- |
| (0.2, 1.3) | 小 | 大 | A (0, 1.571) |
| (1.4, −1.3) | 大 | 小 | B (1.571, −1.571) |
| (0.8, 0.0) | 3.11 | 3.06 | B，**幾乎平手** |
| (0.8, 0.5) | 1.79 | 4.88 | A，差很多 |

**學到的事**

- 解析解會把所有解都列出來；MoveIt 用的數值解是從目前姿勢出發疊代，只會給離起點最近的一組。
- 手臂接近伸直（q2 ≈ 0）時兩組解幾乎等距，選擇很敏感，差一點就翻到另一邊。
- 動畫是對關節角做線性內插，所以手尖走的不是直線。
- `dist` 直接拿角度相減。到 6 軸手臂時，+179° 和 −179° 實際只差 2°，要處理角度繞圈。

## 卡關紀錄

| 問題 | 原因 | 解法 |
| --- | --- | --- |
| `TypeError: bad operand type for abs(): 'ellipsis'` | 程式裡的 `...`（TODO）還沒換成算式 | 把 c2、q1 兩行填上公式 |
| 輸出全是 `unreachable` | 目標 (2.5, 0)、(2, 1) 離基座超過 2 | 這是正確結果；改成搆得到的 (1, 1) 驗證 |
| `pick_closest` 選出 (0.157, 1.257) 這種怪數字 | 把 `for e in (1, -1)` 改成 `(0.8, 0.0)`，e 是手肘方向不是 current | 改回 `(1, -1)`，current 只改在呼叫的地方 |
| `can't open file ik_anim.py` | 在家目錄 `~` 執行，檔案在 `~/ros2_ws` | 先 `cd ~/ros2_ws`；看提示符號確認位置 |
| 跑完沒有 GIF | `ik_anim.py` 裡其實是舊的 IK 程式（27 行） | 用 `cat > ik_anim.py << 'EOF'` 整份覆寫，再用 `wc -l`、`tail` 確認 |
| `\\wsl$\...: command not found` | Windows 路徑貼進了 WSL 終端機 | 路徑只能貼在檔案總管網址列，或在 WSL 用 `explorer.exe .` |

**心得**：改完檔要存檔再重跑，GIF 才會更新；用 `wc -l` 和 `tail` 看檔案內容，比只看檔名可靠。
