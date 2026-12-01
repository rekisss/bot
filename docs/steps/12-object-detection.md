# 12｜物體辨識：鏡頭找到東西 → 算出 3D 座標 → 手臂過去

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 11 深度相機避障](11-octomap.md) · [13 夾力控制 →](13-grip-force.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：在照片上找到物體，配上深度算出它在手臂眼中的 3D 位置，讓手臂走過去。先用顏色找，再換成 AI（YOLO）。
> - **為什麼要做**：手臂要知道東西「在哪」才能去夾。
> - **看不懂先複習**：[12.2 像素 → 3D](../basics.md#ch12)、[4 TF](../basics.md#ch4)（完全新手從 [從零看懂](../basics.md) 第 1 章開始）


**過關條件**：Gazebo 裡隨便放一個紅色方塊，程式自己算出它在 `base_link` 的座標（誤差 2 cm 內），r005 的 `tool0` 移到它正上方 5 cm。

**對應專題架構第 2 環**：物體辨識（微調即可）。r005 還沒有夾爪，所以這步先做到「走到正上方」；真的夾起來留到 13、14 加夾爪後。

**分兩段**：A 先用 OpenCV 顏色辨識把**整條管線**接通（04 追紅球做過）；B 再把「找物體」那一行換成 YOLO。管線對了，換辨識器只動一個函式。

> 標 ⚠️ 的地方先查再改。

---

## 觀念：像素怎麼變成手臂座標

```
彩色影像 → 找到物體中心像素 (u, v)
深度影像 → 同一個像素的距離 Z（公尺）
camera_info → 相機內參 fx, fy, cx, cy

相機座標（camera_link_optical）：
  X = (u − cx) · Z / fx
  Y = (v − cy) · Z / fy
  Z = Z

TF：camera_link_optical → base_link  ← 11 在 URDF 裝相機時就定好了
```

和 08 找方塊位置「方塊 − 底座」是同一件事，只是這次讓 TF 幫你算。

## A-1：建自己的應用套件（10 建過就跳過）

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python r005_apps \
  --dependencies rclpy sensor_msgs geometry_msgs cv_bridge tf2_ros tf2_geometry_msgs
```

## A-2：`locate_object.py`

`~/ros2_ws/src/r005_apps/r005_apps/locate_object.py`

```python
#!/usr/bin/env python3
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  讓 tf.transform 認得 PointStamped


class Locate(Node):
    def __init__(self):
        super().__init__('locate_object')
        self.bridge = CvBridge()
        self.K = None          # 相機內參
        self.depth = None      # 最新一張深度圖
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 10)
        self.create_subscription(Image, '/camera/image', self.on_image, 10)
        self.pub = self.create_publisher(PointStamped, '/target_point', 10)

    def on_info(self, msg):
        self.K = msg.k                        # [fx,0,cx, 0,fy,cy, 0,0,1]

    def on_depth(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')

    # ★ 只有這個函式在「找物體」；B 段換成 YOLO 只改這裡
    def find_pixel(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) | \
               cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
        m = cv2.moments(mask)
        if m['m00'] < 50:                     # 紅色太少 = 沒看到
            return None
        return int(m['m10'] / m['m00']), int(m['m01'] / m['m00'])

    def on_image(self, msg):
        if self.K is None or self.depth is None:
            return
        px = self.find_pixel(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        if px is None:
            return
        u, v = px
        z = float(self.depth[v, u])
        if not np.isfinite(z) or z <= 0:
            return
        fx, cx, fy, cy = self.K[0], self.K[2], self.K[4], self.K[5]

        p = PointStamped()
        p.header.stamp = msg.header.stamp
        p.header.frame_id = 'camera_link_optical'
        p.point.x = (u - cx) * z / fx
        p.point.y = (v - cy) * z / fy
        p.point.z = z
        try:
            q = self.tf.transform(p, 'base_link', timeout=Duration(seconds=0.2))
        except Exception as e:
            self.get_logger().warn(f'TF 還沒好：{e}')
            return
        self.pub.publish(q)
        self.get_logger().info(
            f'像素 ({u},{v}) 深度 {z:.2f} m → base_link '
            f'({q.point.x:.3f}, {q.point.y:.3f}, {q.point.z:.3f})')


def main():
    rclpy.init()
    rclpy.spin(Locate())
    rclpy.shutdown()


if __name__ == '__main__':      # B 段在 venv 裡直接用 python3 跑時需要
    main()
```

`setup.py` 的 `entry_points` 加 `'locate_object = r005_apps.locate_object:main',`，然後 `rb`。

## A-3：放紅方塊、驗證座標

```bash
pkill -9 -f "gz sim"
ros2 launch r005_arm one_arm.launch.py                                          # A
ros2 run ros_gz_sim create -name red_box -x 0.35 -y 0.1 -z 0.03 -string '<sdf version="1.9"><model name="red_box"><link name="l"><inertial><mass>0.05</mass></inertial><collision name="c"><geometry><box><size>0.04 0.04 0.04</size></box></geometry></collision><visual name="v"><geometry><box><size>0.04 0.04 0.04</size></box></geometry><material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual></link></model></sdf>'   # B
ros2 run r005_apps locate_object --ros-args -p use_sim_time:=true               # C
```

✅ C 印出來的座標 ≈ 方塊位置 − 底座位置（底座在原點的話就是 (0.35, 0.10, 0.02) 附近）。差 2 cm 內就對了。📸 `12-1_座標驗證.png`

差很多 → 先在 RViz 加 `/camera/points` 和 TF，看方塊的點落在哪。

## A-4：手臂走到正上方（過關）

複製 10 的 `r005_goto.py` 成 `goto_target.py`：

1. 訂閱 `/target_point`，收到第一筆就記下來
2. 目標 = (x, y, z + 0.05)，交給 MoveIt 規劃（MoveIt 要先開，同 10 步驟 7）
3. 執行完印「到了」

✅ **過關**：移動紅方塊到另一個位置重跑，手臂跟著換位置。📸 錄影 `12-2_看到就走過去.mp4`

---

## B：換成 YOLO

### B-1：裝 YOLO（用獨立環境，不弄髒 ROS）

```bash
sudo apt install -y python3-venv
python3 -m venv --system-site-packages ~/venvs/yolo     # 看得到 ROS 的 rclpy
source ~/venvs/yolo/bin/activate
pip install ultralytics "numpy<2"                        # numpy 2 會讓 cv_bridge 壞掉
python -c "from ultralytics import YOLO; print(YOLO('yolo11n.pt').names[39])"   # 印出 bottle
```

之後跑 YOLO 程式前都要先 `source ~/venvs/yolo/bin/activate`。

### B-2：只改 find_pixel

```python
from ultralytics import YOLO
# __init__ 裡加：
self.model = YOLO('yolo11n.pt')
self.target = 'bottle'          # 要找的類別名稱

def find_pixel(self, bgr):
    r = self.model(bgr, verbose=False)[0]
    best = None
    for b in r.boxes:
        if r.names[int(b.cls)] == self.target and (best is None or b.conf > best.conf):
            best = b
    if best is None:
        return None
    x1, y1, x2, y2 = best.xyxy[0].tolist()
    return int((x1 + x2) / 2), int((y1 + y2) / 2)
```

在 venv 裡直接跑（不經 `ros2 run`，才會用到 venv 的 Python）：

```bash
source ~/venvs/yolo/bin/activate
python3 ~/ros2_ws/src/r005_apps/r005_apps/locate_object.py --ros-args -p use_sim_time:=true
```

### B-3：讓 YOLO 認得模擬裡的東西

COCO 預訓練模型認不得 Gazebo 的純色方塊。兩條路：

| 做法 | 什麼時候用 |
| --- | --- |
| 從 Gazebo Fuel 放真實外觀的模型（罐子、杯子） | 先試，⚠️ 解析度太低會抓不到，把 11 的相機改成 640×480 |
| 自己微調：截 50–100 張模擬畫面、標框、`yolo train` | 預訓練抓不到，或要辨識專題自己的零件 |

微調流程（之後實機也是同一套）：

```bash
# 1. 存影像：另寫一個小 node 每秒存一張 /camera/image 到 ~/dataset/images
# 2. 標框：Roboflow（網頁）或 labelImg，匯出 YOLO 格式
# 3. 訓練（RTX 5060 Ti 約幾分鐘）
yolo detect train data=~/dataset/data.yaml model=yolo11n.pt epochs=50 imgsz=640
# 4. 把 find_pixel 的模型換成 runs/detect/train/weights/best.pt
```

✅ B 過關：YOLO 版本也能讓手臂走到物體上方。📸 `12-3_YOLO框.png`

---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| （做的時候遇到就補上） | | |

---

> 🧭 [總操作手冊](../guide.md) · [步驟總覽](README.md) · [← 11 深度相機避障](11-octomap.md) · [13 夾力控制 →](13-grip-force.md) · [指令網站](https://rekisss.github.io/bot/)
