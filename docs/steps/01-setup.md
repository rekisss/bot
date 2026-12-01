# 01｜環境建置（2026-09-30）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [02 ROS 2 基礎 →](02-ros2-basics.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：在 Windows 裡裝一台「小 Linux」，再裝上機器人軟體 ROS 2 和模擬器 Gazebo，讓顯示卡幫忙畫圖。
> - **為什麼要做**：機器人軟體大多只能在 Linux 跑；之後每一步都在這個環境裡做。
> - **看不懂先複習**：[2 電腦環境](../basics.md#ch2)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


目標：在 Windows 11 上用 WSL2 跑 Ubuntu 24.04，裝好 ROS 2 Jazzy、Gazebo Harmonic、MoveIt 2，而且 Gazebo 要用顯示卡畫圖。

**過關條件**：talker / listener 互傳成功，`glxinfo -B` 顯示 D3D12（NVIDIA）。

> 只有步驟 1 在 Windows 的 PowerShell 打，其餘全部在 Ubuntu 終端機打。一次貼一行，跑完再貼下一行。輸入 `sudo` 密碼時畫面不會顯示字，這是正常的。

---

## 步驟 1：裝 Ubuntu 24.04（PowerShell，系統管理員）

```powershell
wsl --install -d Ubuntu-24.04
```

裝完重開機，打開「Ubuntu 24.04 LTS」，設定 Linux 帳號（我的是 `rekis`）和密碼。

> ⚠️ Microsoft Store 裡不寫版本號的「Ubuntu」會裝到 26.04，ROS 2 Jazzy 不支援。一定要選 **Ubuntu 24.04 LTS**。

## 步驟 2：確認顯示卡有抓到

```bash
nvidia-smi
```

看到 `RTX 5060 Ti` 就對了。**不要**在 Ubuntu 裡另外裝 NVIDIA 驅動，Windows 的驅動會自動共用。

## 步驟 3：裝 ROS 2 Jazzy

來源：[ROS 2 官方安裝文件](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

**3a. 設定語系**

```bash
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

**3b. 加入 ROS 軟體來源**

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

**3c. 安裝，並讓每個終端機自動載入**

```bash
sudo apt update && sudo apt upgrade
sudo apt install ros-jazzy-desktop ros-dev-tools
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**3d. 測試**：開兩個 Ubuntu 視窗。

```bash
ros2 run demo_nodes_cpp talker      # 視窗 A
ros2 run demo_nodes_py listener     # 視窗 B
```

視窗 B 印出 `I heard: [Hello World: N]` 就成功。

## 步驟 4：裝 Gazebo、ros2_control、MoveIt

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-moveit
```

## 步驟 5：讓 Gazebo 用顯示卡畫圖

用 `code ~/.bashrc` 打開，在最後面加：

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GALLIUM_DRIVER=d3d12
```

存檔後 `source ~/.bashrc`。

## 步驟 6：檢查

```bash
sudo apt install mesa-utils
glxinfo -B
```

| 看到 | 代表 |
| --- | --- |
| `D3D12 (NVIDIA ...)` | ✅ 用顯示卡 |
| `llvmpipe` | ❌ 用 CPU 畫，Gazebo 會很卡，回去檢查步驟 5 |

再開一次 Gazebo 確認：`gz sim shapes.sdf`。

## 步驟 7：建工作區和 `~/.bashrc` 常用設定

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws && colcon build
```

之後陸續加進 `~/.bashrc` 的設定（全部都是之後章節會用到的）：

```bash
source ~/ros2_ws/install/setup.bash                       # 新終端機自動認得自己的套件
alias rb='cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash'
export GZ_SIM_RESOURCE_PATH=~/gazebo_models               # Gazebo 找離線模型（Week 3-4）
export GZ_IP=127.0.0.1                                    # WSL 下 Gazebo 程式互相找得到
```

VS Code：Windows 端裝 **WSL** 擴充套件，在 Ubuntu 打 `cd ~/ros2_ws && code .`，左下角要顯示 `WSL: Ubuntu-24.04`。

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| `ros2: command not found` | 開到 26.04 的「Ubuntu」視窗，或沒 source | 開「Ubuntu 24.04 LTS」；確認 `~/.bashrc` 有 `source /opt/ros/jazzy/setup.bash` |
| 在 PowerShell 打 Linux 指令沒反應 | 人還在 Windows | 先打 `wsl` 或直接開 Ubuntu |
| `glxinfo` 顯示 llvmpipe | 沒設 `GALLIUM_DRIVER` | 步驟 5 |
| Gazebo 畫面全黑或閃退 | 新渲染引擎在 WSL 不穩 | `gz sim --render-engine ogre` |
| 讀寫檔很慢 | 工作資料夾放在 `/mnt/c/` | 一律放在 `~/ros2_ws` |
| `systemd-binfmt` 錯誤 | WSL 小問題 | 可忽略 |

## 安全守則

- 指令只從官方來源複製：docs.ros.org、gazebosim.org、moveit.picknik.ai、教材本身的 GitHub。
- 看到 `curl ... | bash` 或來源不明的 `sudo` 指令，先別跑，貼來問。
- `git clone` 前看一下 GitHub 專案的星星數和最近更新時間。

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [02 ROS 2 基礎 →](02-ros2-basics.md) · [指令網站](https://rekisss.github.io/bot/)
