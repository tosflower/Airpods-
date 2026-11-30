# ROS 2 主动视觉采集

采集主机运行 AirPods、ZED 2i 和双目同步节点。ZED 节点用同一次采集发布左右图，同步节点生成并排预览和每帧运动标签。运行环境使用本机时钟，实机采集时保持 `use_sim_time` 关闭。外部里程计和转轴反馈的时间戳也应使用同一时钟基准。

## 构建和启动

在安装了 ROS 2 Humble、`colcon` 和 ZED SDK 的主机上执行。ZED Python 绑定需要能在加载 ROS 环境后的 `python3` 中导入。AirPods 要先在 Ubuntu 蓝牙中配对并连接。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths . --ignore-src -r -y
python3 -c 'import pyzed.sl as sl; print(sl.Camera.get_sdk_version())'
colcon build --packages-select mousepods_ros
source install/setup.bash
ros2 launch mousepods_ros active_vision.launch.py
```

默认 ZED 使用 HD720、30 FPS，AirPods 节点发布头部数据和舵机目标。串口舵机默认关闭，查看目标或完成标定后可启用。首条有效姿态将标定为正前方，对应舵机目标 90°，蓝牙重连时会重新标定。

```bash
ros2 launch mousepods_ros active_vision.launch.py \
  servo_enabled:=true servo_port:=/dev/ttyACM0 \
  base_odom_topic:=/wheel/odom
```

将 `/wheel/odom` 换成真实底盘的 `nav_msgs/msg/Odometry`，确认其航向遵循绕 Z 轴逆时针为正。未接底盘里程计时，头部偏航以启动时的世界朝向为零点，适合静止底盘调试。提供底盘话题后，控制节点扣除底盘自标定后的航向变化。底盘样本超出 100 ms 时不发舵机目标，固件保持最近一次接收的目标。实际跟随方向可用 `servo_invert:=true` 调整，头部转到舵机端点所需的偏航角可用 `yaw_range_deg` 调整。

如果转轴驱动发布实测 `sensor_msgs/msg/JointState`，加上 `servo_joint_topic:=/joint_states servo_joint_name:=camera_yaw_joint`。将话题和关节名换成实际值，位置使用弧度。当前 ESP32 的 PWM 回执只提供已接受的目标角度。

## 预览与录制

桌面打开 `ros2 run rqt_image_view rqt_image_view`，选择 `/zed/preview/image` 可查看左右并排。若只看一侧，可选择对应的左图或右图话题。

手机和采集主机在同一局域网时，可在主机安装 `ros-humble-web-video-server`，运行 `ros2 run web_video_server web_video_server`。在手机浏览器打开 `http://<主机地址>:8080/stream?topic=/zed/preview/image&type=mjpeg`。

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/airpods/head_motion` | `mousepods_ros/msg/HeadMotion` | 原始耳机时间戳、姿态、三轴角速度、去重力加速度、偏航角和偏航角速度、舵机目标 |
| `/servo/angle`、`/servo/accepted_angle` | `std_msgs/msg/Int32` | 舵机目标和固件回执，单位为度 |
| `/zed/left/image_rect_color`、`/zed/right/image_rect_color` | `sensor_msgs/msg/Image` | 校正后的左右图像，同一对帧使用相同采集时间 |
| `/zed/preview/image` | `sensor_msgs/msg/Image` | 左右并排的预览画面 |
| `/zed/pose` | `geometry_msgs/msg/PoseStamped` | ZED 左目光心的局部轨迹，位置单位为米 |
| `/zed/twist` | `geometry_msgs/msg/TwistStamped` | ZED 左目光心的线速度和角速度，以相机 X 前、Y 左、Z 上表示 |
| `/dataset/frame_motion` | `mousepods_ros/msg/FrameMotion` | 按双目时间戳关联的头部运动、相机速度、可用的底盘速度和实测转轴角 |

偏航角速度用连续耳机样本的时间差计算，ZED 线速度和角速度用相邻有效位姿差分，单位分别为 `m/s` 和 `rad/s`。`/zed/twist` 的 `linear.x` 是相机前向速度，底盘前向速度使用对应底盘消息的 `linear.x`。相机随舵机旋转时，其速度可能包含绕轴的切向运动。

`FrameMotion` 按时间戳匹配双目与相机速度，默认等待 65 ms。头部数据使用主机收包时间，底盘和转轴使用各自消息的时间戳，在 50 ms 内取最近样本，并保留原始时间戳。用各个 `*_available` 和 `*_valid` 字段判断数据是否齐全。ZED 跟踪尚未建立、跟踪丢失或差分间隔太长时，不提供该帧的相机速度。

录制左右图和运动消息的一个例子如下。若已接入轮式里程计或转轴编码器，可在命令末尾加上对应的原始输入话题。

```bash
ros2 bag record -o active_vision_bag \
  /zed/left/image_rect_color /zed/right/image_rect_color /zed/pose /zed/twist \
  /airpods/head_motion /servo/angle /servo/accepted_angle /dataset/frame_motion
```

也可在 launch 命令中加上 `svo_path:=/绝对路径/run01.svo2`，用 ZED SDK 保存原生双目与内置传感器数据。AirPods、底盘和舵机数据继续用 rosbag 录制，离线按时间戳对齐。若需要离线恢复深度，保留 ZED 的标定文件。无损 SVO2 与未压缩 ROS 图像同时录制会增加磁盘开销。

## 无硬件检查

加载构建后的环境，在项目根目录运行以下命令。测试验证底盘转向补偿、位姿差分、左右图配对，以及缺失数据的处理。

```bash
ROS_LOCALHOST_ONLY=1 PYTHONPATH="$PWD/ros2:$PWD/desktop:$PWD:${PYTHONPATH:-}" \
  python3 -m unittest discover -s ros2 -v
```
