# Ubuntu 实时读取 AirPods

本目录部署了 [MousePods 的命令行采集组件](https://github.com/starman-tech/Mousepods/tree/714b165541b9f20d5e6612d3d1ad3ff1a7e7e9af)。`upstream/` 保留原始源码和许可，`stream_airpods.py` 复用上游的蓝牙连接和解析函数。采集脚本使用 Python 3.10 和 Ubuntu 的 BlueZ，不需要安装鼠标控制或桌面界面所用的依赖。

1. 在 Ubuntu 的蓝牙设置中配对并连接 AirPods Pro。戴上耳机并转头。
2. 在 Ubuntu 桌面终端运行以下命令查看 10 条样本。有运动数据时，脚本收到首条样本便输出，之后以 25 Hz 输出最新样本。

   ```bash
   cd /home/lee/studydy/mousepods
   python3 stream_airpods.py --count 10
   ```

3. 去掉 `--count 10` 可持续采集，按 Ctrl+C 停止。连接多副耳机时，可用 `bluetoothctl devices` 查看地址，再给脚本传入 `--address AA:BB:CC:DD:EE:FF` 指定已连接的耳机。

每行包含四元数 `orientation_xyzw`、角速度 `angular_velocity_rad_s`（rad/s）、去重力加速度 `user_acceleration_m_s2`（m/s²）和重力向量 `gravity_g`（g）。`sensor_timestamp_ns` 来自耳机数据包。上游判断四元数暂不可用时，`orientation_xyzw` 为 `null`。各向量保留耳机坐标系，接入 ROS2 控制前需要根据佩戴方向标定。

用耳机左右转头控制 ESP32-C3 舵机的启动命令见 [AirPods 舵机控制](desktop/README.md#ubuntu-用-airpods-控制舵机)。

如果 AAP 通道已打开但采集超时，查看 `运动流诊断` 行。该行显示 L2CAP 安全等级、MTU、耳机上报的佩戴状态及收到的报文类型。排查时可暂时让手机断开耳机，戴上两只耳机，保持 Ubuntu 蓝牙连接并转头。

如只想看上游诊断输出的转动速度，可运行 `python3 upstream/airpods_mouse_controller.py --diag --no-web`。使用其中一种读取方式即可。

## 三维姿态仿真

在本目录运行 `python3 simulate_airpods.py`，即可用模拟四元数观察三维头部模型。画面以 1 Hz 更新，支持用鼠标拖动视角。仿真使用 Matplotlib 和 NumPy，无需连接耳机。

运行 `python3 simulate_airpods.py --save airpods_pose_preview.gif` 可借助 Pillow 导出 12 秒的循环动图。

## ROS 2 主动视觉采集

用 AirPods 控制 ZED 2i 转向，查看双目预览，并为每对双目图像关联头部运动、相机速度和可用的底盘里程计。构建、启动与录制命令见 [ROS 2 采集说明](ros2/README.md)。
