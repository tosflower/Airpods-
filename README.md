# ESP32-C3 舵机 USB 控制

Windows 桌面界面和 Linux 上的 ROS 1 / ROS 2 节点使用同一套串口协议。ESP32-C3 需运行包含 `servo_control.c` 的正式 UART 固件；项目 `firmware/build-ascii/esp32c3_gnss.bin` 中已有该版本。烧录和舵机供电见 [固件构建说明](../firmware/BUILD_NOTES.md)。

将电脑或 ARM 主机接到 ESP32-C3 的**原生 USB-Serial/JTAG** 口（VID:PID `303A:1001`）。舵机信号接 GPIO10，电源按舵机规格单独供给，并与 ESP32 共地。固件启动时会把 PWM 设置为 90°。第一次使用可先发送接近 90° 的角度，确认舵机与机构的可动范围后再试端点。

串口使用 115200、8N1。控制端发送 `servo 95\n`，匹配到 `SERVO OK 95` 才显示确认并发布回执。回执表示固件已更新 PWM，实际机械角度需要位置反馈才能确认。一次只用一个程序打开串口，运行前关闭 ESP-IDF monitor、串口助手或另一个控制端。

## Windows 图形界面

可以直接双击 `desktop/dist/ESP32-Servo.exe`（Windows x64 构建产物）。源码运行方式如下，在项目根目录执行。

```powershell
py -3 -m pip install -r .\desktop\requirements.txt
py -3 .\desktop\servo_gui.py
```

选中或输入端口，点击「连接」，然后拖动滑块或输入 0–180° 的整数，点击「发送角度」。检测到唯一一个匹配 USB ID 的开发板时会自动选中端口。刷新列表后可手动改选端口。面板也能在装有 Tk 的 Linux 桌面运行，使用 `python3 desktop/servo_gui.py`。

## Ubuntu 用 AirPods 控制舵机

在 Ubuntu 蓝牙设置中连接 AirPods，把运行舵机固件的 ESP32-C3 接到电脑 USB，并关闭其他占用该串口的程序。戴好耳机、面向正前方，从同时包含 `mousepods` 和 `desktop` 的项目根目录启动。

```bash
python3 mousepods/stream_airpods.py | python3 desktop/servo_airpods.py --port /dev/ttyACM0
```

第一条有效四元数设为 90° 中位。默认将相对偏航 −90°、0°、+90° 分别映射到舵机的 0°、90°、180°，超出范围时停在端点。如果跟随方向相反，给 `servo_airpods.py` 加上 `--invert`。如果希望左右各转 45° 就到端点，使用 `--yaw-range 45`。面向正前方重新启动即可校准中位。

采集按 25 Hz 输出。舵机每秒最多接收 25 个目标，串口忙时跳过中间样本。可以把 `--port /dev/ttyACM0` 换成 `--dry-run`，先在终端查看角度变化。按 Ctrl+C 停止发送，固件保持最后的 PWM 目标。

## ARM Linux 上的 ROS 节点

把 `desktop` 目录复制到 ARM 主机，使用该主机上已安装、已加载环境的 **ROS 1 Noetic（Python 3）** 或 **ROS 2（例如 Humble、Jazzy）**。脚本可由 ROS 环境的 Python 直接运行。依赖 `std_msgs`、相应的 ROS Python 客户端以及 `pyserial`。Ubuntu / Debian 上可安装 `python3-serial`。

```bash
sudo apt install python3-serial
ls -l /dev/serial/by-id/ /dev/ttyACM*
```

示例使用 `/dev/ttyACM0`。有 `/dev/serial/by-id/` 链接时，可把完整链接路径传给 `port`，减少重新插拔导致端口编号变化的问题。如果打开端口报权限错误，用 `ls -l` 查看设备所属组。Ubuntu 上通常是 `dialout`，可用 `sudo usermod -aG dialout "$USER"` 加入后重新登录。

| 话题（默认命名空间） | 方向 | 消息 | 内容 |
| --- | --- | --- | --- |
| `/servo/angle` | 输入 | `std_msgs/Int32`（ROS 1）或 `std_msgs/msg/Int32`（ROS 2） | 0–180 的整数度数 |
| `/servo/accepted_angle` | 输出 | 同上 | 固件确认的 PWM 目标角度 |

端口参数在节点启动时读取，换设备可重启节点并传入新端口。非法角度不会写入设备。通信失败时节点记录错误，出现读写中断时会在下一条有效命令到来后尝试重新打开串口。

### ROS 1 Noetic

在加载 Noetic 环境的各个终端里依次启动 `roscore`、启动节点、监听回执或发命令。从包含 `desktop` 的目录启动节点。

```bash
# 终端 A
roscore

# 终端 B
python3 desktop/servo_ros1.py _port:=/dev/ttyACM0

# 终端 C，可选，先启动以接收下一条回执
rostopic echo /servo/accepted_angle

# 终端 D
rostopic pub -1 /servo/angle std_msgs/Int32 'data: 95'
```

### ROS 2

在各终端加载对应 ROS 2 环境，例如 `source /opt/ros/jazzy/setup.bash`。从包含 `desktop` 的目录启动节点。

```bash
# 终端 A
python3 desktop/servo_ros2.py --ros-args -p port:=/dev/ttyACM0

# 终端 B，可选，先启动以接收下一条回执
ros2 topic echo /servo/accepted_angle

# 终端 C
ros2 topic pub --once /servo/angle std_msgs/msg/Int32 '{data: 95}'
```

## 本地测试

安装 `requirements.txt` 后，从项目根目录运行 `python -m unittest discover -s desktop -v`。测试模拟串口日志、分片回执、拒绝、超时和拔插后的重连。
