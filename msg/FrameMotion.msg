# 双目左右图共用此采集时间戳。内嵌消息保留其原始时间、坐标系和有效标志。
std_msgs/Header header
bool head_available
mousepods_ros/HeadMotion head
bool camera_twist_available
geometry_msgs/TwistStamped camera_twist
bool base_twist_available
geometry_msgs/TwistStamped base_twist
# 可选的转轴位置反馈，来自指定的 JointState 关节。
bool servo_feedback_available
builtin_interfaces/Time servo_feedback_stamp
float64 servo_position_rad
