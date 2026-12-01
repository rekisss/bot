# 02｜ROS 2 基礎（MOGI Week 1-2，2026-09-30 ～ 10 月初）

> 🧭 [總操作手冊](../操作手冊.md) · [步驟總覽](README.md) · [← 01 環境建置](01-環境建置.md) · [03 URDF 與 Gazebo →](03-URDF與Gazebo-Week3-4.md) · [指令網站](https://rekisss.github.io/bot/)

> 💡 **白話版**
> - **這一步在做什麼**：學 ROS 最基本的溝通方式：寫兩支小程式，一支發訊息、一支收訊息，再用一個 launch 檔同時開它們。
> - **為什麼要做**：機器人是很多小程式合作的，先學會它們怎麼互相講話。
> - **看不懂先複習**：[3 ROS 2](../從零看懂.md#ch3)（完全新手從 [從零看懂](../從零看懂.md) 第 1 章開始）


教材：[MOGI-ROS Week-1-2-Introduction-to-ROS2](https://github.com/MOGI-ROS/Week-1-2-Introduction-to-ROS2)

**過關條件**：
- 階段 1：自己寫的 talker 和 listener 互傳訊息
- 階段 2：一個 launch 檔同時開兩個 node，並用 remap、parameter 改設定

> 每寫一個新 node 都是同一個循環：**改 → 存 → rb → run**。
> `rb` = `cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash`

---

## 步驟 0：先學會看終端機

- `rekis@DESKTOP-OOFM2EI:~/ros2_ws$` = 使用者@電腦名:**目前所在資料夾**$。打指令前先看人在哪。
- 教材裡的 `david@david-ubuntu24:~/ros2_ws$ tree -L 4`：**只複製 `$` 右邊**；沒有 `$` 的行是輸出，用來對照。
- 有 `def`、`import` 的是 Python 程式，要**存成 .py 檔**，不是打進終端機。
- 卡在 `>` 提示字元：按 `Ctrl+C`。關程式用 `Ctrl+C`，不要用 `Ctrl+Z`（那只是暫停）。

## 步驟 1：跑內建範例（3.1）

```bash
ros2 run demo_nodes_cpp talker          # 終端機 A：C++ 發送者
ros2 run demo_nodes_py listener         # 終端機 B：Python 接收者
ros2 run turtlesim turtlesim_node       # 終端機 C：烏龜
ros2 run turtlesim turtle_teleop_key    # 終端機 D：方向鍵控制烏龜
rqt_graph                               # 看 node 怎麼用 topic 連起來
```

重點：C++ 和 Python 的 node 可以直接互通；烏龜吃的 `cmd_vel` 訊息，之後的模擬機器人也用同一種。

## 步驟 2：建工作區和套件（3.2）

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python bme_ros2_tutorials_py
```

- 執行前確認提示字元結尾是 `~/ros2_ws/src$`，不然套件會建錯位置（建錯就 `mv 套件 src/`）。
- 不指定 `--build-type` 預設是 C++（ament_cmake）。

## 步驟 3：Hello World（3.3）

1. 在 `~/ros2_ws/src/bme_ros2_tutorials_py/bme_ros2_tutorials_py/` 新增 `hello_world.py`：

```python
#!/usr/bin/env python3
import rclpy

def main(args=None):
    rclpy.init(args=args)                           # 啟動 ROS2
    node = rclpy.create_node('python_hello_world')  # 建立一個 Node
    node.get_logger().info("Hello, ROS2!")          # 用 ROS 的 log 印訊息
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

2. 在 `setup.py` 的 `'console_scripts': [` 裡註冊：

```python
'py_hello_world = bme_ros2_tutorials_py.hello_world:main',
```

3. 建置並執行：

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
ros2 run bme_ros2_tutorials_py py_hello_world
```

看到 `[INFO] [時間戳] [python_hello_world]: Hello, ROS2!`。時間戳和 node 名稱就是「這是 ROS node」的證據。

4. 一勞永逸：`echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc`

## 步驟 4：Publisher 和 Subscriber（3.4、3.6）

用下面「程式碼模板」的 1、2 號，各存成 `publisher_oop.py`、`subscriber_oop.py`，在 `setup.py` 註冊後 `rb`：

```bash
ros2 run bme_ros2_tutorials_py py_publisher_oop     # 終端機 A
ros2 run bme_ros2_tutorials_py py_subscriber_oop    # 終端機 B
ros2 topic list                                      # 終端機 C：看到 /topic
ros2 topic echo /topic
```

✅ **階段 1 過關**：B 印出 `I heard: Hello, world: N`。

## 步驟 5：Launch 檔一次開兩個（3.8）

1. 建一個專放 launch 的 C++ 套件：

```bash
cd ~/ros2_ws/src
ros2 pkg create bme_ros2_tutorials_bringup
mkdir -p bme_ros2_tutorials_bringup/launch
```

2. 在它的 `CMakeLists.txt` 的 `ament_package()` **上面**加（模板 6）。
3. 新增 `launch/publisher_subscriber.launch.py`（模板 5）。檔名要含 `launch`。
4. `rb`，然後：

```bash
ros2 launch bme_ros2_tutorials_bringup publisher_subscriber.launch.py
```

✅ **階段 2 過關**：一個指令同時看到兩個 node 的 log。

## 步驟 6：Remap（3.9）

在 launch 的 `Node(...)` 加 `remappings=[("topic", "another_topic")]`。實驗：只改一邊 → 斷線；兩邊都改 → 接回。

## 步驟 7：Parameter（4）

1. Publisher 加 `declare_parameter`（模板 3）。
2. 執行中改：

```bash
ros2 param list /my_publisher
ros2 param set /my_publisher published_text NTUT
```

3. 從 launch 設定：`parameters=[{"published_text": "NTUT"}]`

陷阱：`get_parameter` 只放在 `__init__` 的話，執行中改不動；要放進 callback 每次重讀。

## 步驟 8：Service（5）

1. 建介面套件，放 `srv/CustomCalc.srv`（模板 6b）：

```bash
cd ~/ros2_ws/src
ros2 pkg create bme_ros2_tutorials_interfaces
mkdir -p bme_ros2_tutorials_interfaces/srv
```

2. 改 `CMakeLists.txt`、`package.xml`（模板 6b），`rb`，確認：

```bash
ros2 interface show bme_ros2_tutorials_interfaces/srv/CustomCalc
```

3. Python 套件的 `package.xml` 加 `<depend>bme_ros2_tutorials_interfaces</depend>`。
4. 寫 Server、Client（模板 6c、6d），註冊、`rb`：

```bash
ros2 run bme_ros2_tutorials_py py_service_server        # 終端機 A
ros2 run bme_ros2_tutorials_py py_service_client 3 4    # 終端機 B → 印出 7
ros2 service call /custom_calc bme_ros2_tutorials_interfaces/srv/CustomCalc "{a: 3, b: 4}"
```

---

## 程式碼模板（複製後改名字就能用）

所有 Python node 都是同一個骨架：init → 建 node → spin → 關閉，差別只在 `__init__` 裡建什麼、callback 做什麼。

### 1. Publisher（timer 版，課程推薦）

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MyPublisherNode(Node):
    def __init__(self):
        super().__init__("python_publisher_oop")                      # Node 名字
        self.publisher_ = self.create_publisher(String, 'topic', 10)  # 型別, topic 名, 佇列長度
        self.timer = self.create_timer(0.5, self.timer_callback)      # 週期（秒）, 要叫的函式
        self.i = 0

    def timer_callback(self):                                          # ROS 每 0.5 秒自動叫
        msg = String()
        msg.data = f"Hello, world: {self.i}"
        self.i += 1
        self.get_logger().info(f'Publishing: "{msg.data}"')
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MyPublisherNode()
    rclpy.spin(node)          # 待命到 Ctrl+C
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
```

### 2. Subscriber

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MySubscriberNode(Node):
    def __init__(self):
        super().__init__("python_subscriber_oop")
        self.subscriber_ = self.create_subscription(String, 'topic', self.subscriber_callback, 10)

    def subscriber_callback(self, msg):                   # 訊息到達時 ROS 自動叫
        self.get_logger().info(f"I heard: {msg.data}")

def main(args=None):
    rclpy.init(args=args)
    node = MySubscriberNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
```

### 3. 有 Parameter 的 Publisher（只列與模板 1 不同的地方）

```python
    def __init__(self):
        super().__init__("python_publisher_with_parameter")
        self.declare_parameter("published_text", "MOGI")      # 裝旋鈕：名字, 預設值
        ...

    def timer_callback(self):
        text = self.get_parameter("published_text").value     # ⚠️ 放 callback 裡才能即時改
        msg.data = f"{text}: {self.i}"
        ...
```

### 4. setup.py 登記指令（Python 套件）

```python
    entry_points={
        'console_scripts': [
            'py_hello_world = bme_ros2_tutorials_py.hello_world:main',
            'py_publisher_oop = bme_ros2_tutorials_py.publisher_oop:main',
            'py_subscriber_oop = bme_ros2_tutorials_py.subscriber_oop:main',
            'py_publisher_param = bme_ros2_tutorials_py.publisher_param:main'
        ],
    },
```

- 格式：`'指令名 = 套件名.檔名(不含.py):main'`
- ⚠️ 除了最後一行，**每行結尾都要逗號**。改完一定要 `rb`。

### 5. Launch file（含 remap + parameter）

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ld = LaunchDescription()

    publisher_node = Node(
        package="bme_ros2_tutorials_py",
        executable="py_publisher_param",              # setup.py 裡 = 左邊的名字
        name="my_publisher",                          # 會蓋掉程式裡的 Node 名字
        remappings=[("topic", "another_topic")],      # ⚠️ [( 舊名, 新名 )]
        parameters=[{"published_text": "NTUT"}]       # ⚠️ [{ 名字: 值 }]
    )

    subscriber_node = Node(
        package="bme_ros2_tutorials_py",
        executable="py_subscriber_oop",
        name="my_subscriber",
        remappings=[("topic", "another_topic")]       # 兩邊要改成同一個名字才接得上
    )

    ld.add_action(publisher_node)     # 每個 Node 都要 add_action
    ld.add_action(subscriber_node)
    return ld
```

- 檔名要含 `launch`：`publisher_subscriber.launch.py`，放在 `bme_ros2_tutorials_bringup/launch/`。

### 6. CMakeLists.txt 安裝 launch 資料夾（bringup 套件）

```cmake
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)
```

- 加在 `ament_package()` **上面**。

### 6b. 自訂 Service 介面（interfaces 套件）

`~/ros2_ws/src/bme_ros2_tutorials_interfaces/srv/CustomCalc.srv`：

```
int64 a
int64 b
---
int64 result
```

CMakeLists.txt（⚠️ 放在 `ament_package()` 上面）：

```cmake
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/CustomCalc.srv"
)
```

package.xml（放在 `<buildtool_depend>ament_cmake</buildtool_depend>` 下面）：

```xml
<buildtool_depend>rosidl_default_generators</buildtool_depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

使用它的 Python 套件的 package.xml 加：`<depend>bme_ros2_tutorials_interfaces</depend>`

### 6c. Service Server

```python
#!/usr/bin/env python3
from bme_ros2_tutorials_interfaces.srv import CustomCalc
import rclpy
from rclpy.node import Node

class MyService(Node):
    def __init__(self):
        super().__init__('my_service')
        self.srv = self.create_service(CustomCalc, 'custom_calc', self.custom_calc_callback)

    def custom_calc_callback(self, request, response):   # 有人打電話時 ROS 自動叫
        response.result = request.a + request.b
        self.get_logger().info('Incoming request\na: %d b: %d' % (request.a, request.b))
        return response                                    # ⚠️ 一定要 return

def main():
    rclpy.init()
    node = MyService()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 6d. Service Client

```python
#!/usr/bin/env python3
import sys
from bme_ros2_tutorials_interfaces.srv import CustomCalc
import rclpy
from rclpy.node import Node

class MyServiceClientAsync(Node):
    def __init__(self):
        super().__init__('my_service_client_async')
        self.cli = self.create_client(CustomCalc, 'custom_calc')
        while not self.cli.wait_for_service(timeout_sec=1.0):      # 等客服上班
            self.get_logger().info('service not available, waiting again...')
        self.req = CustomCalc.Request()

    def send_request(self, a, b):
        self.req.a = a
        self.req.b = b
        return self.cli.call_async(self.req)                       # 拿號碼牌

def main():
    rclpy.init()
    client = MyServiceClientAsync()
    future = client.send_request(int(sys.argv[1]), int(sys.argv[2]))
    rclpy.spin_until_future_complete(client, future)               # 等叫號
    response = future.result()
    client.get_logger().info('Result of custom_calc: for %d + %d = %d' %
        (int(sys.argv[1]), int(sys.argv[2]), response.result))
    client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

```bash
ros2 run bme_ros2_tutorials_py py_service_server                       # 終端機 A
ros2 run bme_ros2_tutorials_py py_service_client 3 4                   # 終端機 B
ros2 service call /custom_calc bme_ros2_tutorials_interfaces/srv/CustomCalc "{a: 3, b: 4}"   # 手動打
ros2 interface show bme_ros2_tutorials_interfaces/srv/CustomCalc        # 看格式
```


---

## 卡關紀錄

| 症狀 | 原因 | 解法 |
| --- | --- | --- |
| `syntax error near unexpected token '('` | 把 Python 貼進終端機 | `Ctrl+C`，改存成 .py |
| `david@...: No such file or directory`、`└──: command not found` | 連提示字元、輸出一起複製 | 只複製 `$` 右邊 |
| 套件建在 `ros2_ws/` 而不是 `src/` | 建套件時人不在 src | `mv 套件 src/` |
| nano 底部 `File Name to Write:` 出現一串程式 | 按 Ctrl+O 後又貼上 | `Ctrl+C` 取消，再 `Ctrl+O` → Enter |
| `Package '...' not found` | 這個終端機沒 source | `source ~/ros2_ws/install/setup.bash` |
| `No executable found` | setup.py 沒註冊或沒 build | 檢查 `entry_points` → `rb` |
| `ModuleNotFoundError` | .py 位置或檔名錯 | `find ~/ros2_ws/src -name "*檔名*"` |
| `setup() was never called` | setup.py 結構被改壞 | 只改 `[ ]` 裡面 |
| `Expected 'remap_rule' ... got 'topic'` | 寫成 `[("topic")]` | `[("舊", "新")]` |
| `Could not find ... 'rosidl_interfaces'` | 介面沒產生 | rosidl 放在 `ament_package()` 上面、package.xml 三行補齊 |
| `waiting for service to become available` | Server 沒開 | 先開 Server |
| `can't find '.../launch'` | CMakeLists 登記了但資料夾不存在 | `mkdir launch` |
| 提示字元是 `PS ...>` | VS Code 開在 Windows 模式 | 左下 `><` → Reopen Folder in WSL |
| 改了程式沒變 | 跑的是舊版 | `rb` 後 `Ctrl+C` 重開 |

---

> 🧭 [總操作手冊](../操作手冊.md) · [步驟總覽](README.md) · [← 01 環境建置](01-環境建置.md) · [03 URDF 與 Gazebo →](03-URDF與Gazebo-Week3-4.md) · [指令網站](https://rekisss.github.io/bot/)
