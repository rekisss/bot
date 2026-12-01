# 04｜Gazebo 感測器（MOGI Week 5-6，2026-10-12 ～ 10-13）

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 03 URDF 與 Gazebo](03-urdf-gazebo.md) · [05 模擬手臂 →](05-sim-arm.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：幫小車裝上相機、IMU、深度相機，最後讓它用相機自己追紅球。
> - **為什麼要做**：學會「加感測器三步驟」；追紅球是之後「看到物體、走過去」的前身。
> - **看不懂先複習**：[6 感測器](../basics.md#ch6)、[5 bridge](../basics.md#ch5)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


教材：[MOGI-ROS Week-5-6-Gazebo-sensors](https://github.com/MOGI-ROS/Week-5-6-Gazebo-sensors)

兩個套件：`bme_gazebo_sensors`（URDF、launch、設定，沒有程式）和 `bme_gazebo_sensors_py`（Python 程式）。

**過關條件**：相機、IMU、RGBD 點雲都在 RViz 看得到；OpenCV 讓車子自己追紅球。

> 教材細節以 MOGI README 為準，這裡記的是我實際做的順序、關鍵指令和踩過的坑。

---

## 加任何感測器都是這三步

1. `.urdf`：感測器**裝在哪**（新增 link + fixed joint）→ 換實機時保留
2. `.gazebo`：**模擬**感測器的規格（解析度、更新率、雜訊）→ 換實機時改成真驅動
3. launch 檔的 `parameter_bridge`：加一行 topic，ROS 才收得到

改完要 `Ctrl+C` 重開 launch（`--symlink-install` 只省掉 build，不能省掉重開）。

## 步驟 0：下載教材、裝套件

```bash
cd ~/ros2_ws/src
git clone -b starter-branch https://github.com/MOGI-ROS/Week-5-6-Gazebo-sensors
sudo apt install ros-jazzy-ros-gz-image ros-jazzy-compressed-image-transport ros-jazzy-topic-tools
cd ~/ros2_ws && rb
```

## 步驟 1：相機

1. URDF 加 `camera_link`（盒子）和 `camera_link_optical`（只是座標系）。
2. `.gazebo` 加 camera sensor。
3. bridge 加相機影像和 `camera_info`。
4. 開模擬並看畫面：

```bash
ros2 launch bme_gazebo_sensors spawn_robot.launch.py
ros2 run rqt_image_view rqt_image_view          # 下拉選 /camera/image
```

為什麼要 optical frame：ROS 慣例 X 前 / Y 左 / Z 上；影像慣例 X 右 / Y 下 / Z 前。

## 步驟 2：影像壓縮（image transport）

改用 `ros_gz_image` 的 `image_bridge`，會多出 `/camera/image/compressed`。

```bash
ros2 topic bw /camera/image                 # 原始：每張約 0.92 MB
ros2 topic bw /camera/image/compressed      # 壓縮後：每張約 9 KB
ros2 run rqt_reconfigure rqt_reconfigure    # 調 jpeg_quality
ros2 param set /ros_gz_image camera.image.compressed.jpeg_quality 20
```

RViz 看壓縮影像時找不到 `camera_info`：加一個 `topic_tools` 的 relay node。

## 步驟 3：IMU + EKF

1. URDF 加 `imu_link`，`.gazebo` 加 IMU sensor，bridge 加 `/imu`。
2. 看數值：

```bash
ros2 topic echo /imu --once      # 靜止時 linear_acceleration.z ≈ 9.8
```

3. 加 `robot_localization` 的 EKF（`config/ekf.yaml`），融合 IMU 和輪子里程計。
4. **把 bridge 的 `/tf` 那行註解掉**，`odom → base_footprint` 改由 EKF 發。
5. 實驗：開車撞牆。Gazebo 裡車停住、RViz 裡的車繼續跑，因為輪子和 IMU 分不出「等速前進」和「卡住」。

## 步驟 4：RGBD 深度相機與點雲

1. `.gazebo` 加 `rgbd_camera`，bridge 加 depth image 和 points。
2. RViz：Add → PointCloud2 → topic 選 points。
3. 點雲方向歪掉：把 RGBD 的 `optical_frame_id` 改成 `camera_link`。
4. RViz 只有 2-3 fps：Decay Time 改回 0；`update_rate` 降到 10、`visualize` 設 false。

成果：掃出房間和消防栓的點雲（學習歷程截圖 02、03）。

## 步驟 5：OpenCV 追紅球（chase_the_ball.py）

1. 在 `bme_gazebo_sensors_py/bme_gazebo_sensors_py/` 新增 `chase_the_ball.py`。原理：一個 node 同時聽 `/camera/image`、說 `/cmd_vel`。

```python
# 核心邏輯（節錄）
self.create_subscription(Image, 'camera/image', self.image_callback, 1)
self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")      # ROS 影像 → OpenCV
redMask = self.threshold_binary(R, (220, 255))      # 只留紅色
c = max(contours, key=cv2.contourArea)               # 最大的紅色區塊
M = cv2.moments(c)
cx = int(M["m10"] / M["m00"])                        # 重心 x

if abs(cols/2 - cx) > 20:                            # 偏離中心超過 20 像素
    msg.angular.z = 0.2 if cols/2 > cx else -0.2     # 轉過去
else:
    msg.linear.x = 0.2                               # 對準了就前進
self.publisher.publish(msg)
```

2. `setup.py` 註冊 `'chase_the_ball = bme_gazebo_sensors_py.chase_the_ball:main'`，**新增檔案一定要 `rb`**。
3. 生一顆紅球（-name 每次要不同）：

```bash
ros2 run ros_gz_sim create -name red_ball -x 2.5 -y 0.0 -z 0.3 -string '<sdf version="1.9"><model name="red_ball"><link name="link"><inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial><collision name="c"><geometry><sphere><radius>0.1</radius></sphere></geometry></collision><visual name="v"><geometry><sphere><radius>0.1</radius></sphere></geometry><material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><emissive>0.6 0 0 1</emissive></material></visual></link></model></sdf>'
```

4. 執行（先關掉 teleop）：

```bash
ros2 run bme_gazebo_sensors_py chase_the_ball
```

OpenCV 視窗按 `q` 結束。

**發現**：只看紅色通道分不出紅色和白色（白色的 R 也是 255），這就是之後要換 YOLO 的原因。

✅ **Week 5-6 完成（10/13）**

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| 感測器 topic 不見 | 不知道是哪一段斷掉 | `gz topic -l` 和 `ros2 topic list` 各查一次：Gazebo 有、ROS 沒有 → bridge 少一行；兩邊都沒有 → `.urdf` / `.gazebo` |
| 在終端機打 `xxx.py` 路徑出現 `No such file` | 路徑不是指令 | 前面接 `code` / `cat` / `ls` |
| `IndentationError: unexpected indent` | launch 檔縮排不齊 | 每個 `xxx = Node(` 對齊 4 格 |
| `'(' was never closed` | 貼不完整 | VS Code 點括號看配對 |
| `XML parsing error: not well-formed` | 註解裡又有註解 | `<!-- -->` 不能套娃 |
| 加 EKF 後 TF 亂跳 | 兩個 node 同時發同一段 TF | bridge 的 `/tf` 註解掉；`ros2 topic info /tf --verbose` 查是誰在發 |
| 車子抽搐亂跑 | teleop 和 chase_the_ball 同時發 `/cmd_vel` | 一次只開一個控制程式 |
| `No executable found` | 新增 .py 或改 setup.py 沒 build | `rb` |
| 廣角相機畫面怪 | 教材已知 bug | 跳過 |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 03 URDF 與 Gazebo](03-urdf-gazebo.md) · [05 模擬手臂 →](05-sim-arm.md) · [指令網站](https://rekisss.github.io/bot/)
