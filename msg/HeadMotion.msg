# header.stamp 为主机收到 AirPods 样本的 ROS 时间。姿态及原始 IMU 向量沿用 AirPods 坐标约定。
std_msgs/Header header
uint64 sensor_timestamp_ns
bool orientation_valid
geometry_msgs/Quaternion orientation
geometry_msgs/Vector3 angular_velocity_rad_s
geometry_msgs/Vector3 linear_acceleration_m_s2

# 相对启动零位的水平偏航，单位 rad。启用车身补偿时使用邻近的底盘里程计。
bool yaw_valid
bool body_compensated
builtin_interfaces/Time body_stamp
float64 yaw_rad
bool yaw_rate_valid
float64 yaw_rate_rad_s
# 仅在 yaw_valid 为 true 时有意义。角度单位为度，表示舵机控制目标。
int32 servo_target_deg
