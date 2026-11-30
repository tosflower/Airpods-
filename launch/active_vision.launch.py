"""启动 AirPods、ZED 2i、双目同步预览和可选的 ESP32 舵机。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument("launch_airpods", default_value="true", description="连接 AirPods"),
        DeclareLaunchArgument("launch_zed", default_value="true", description="打开 ZED 相机"),
        DeclareLaunchArgument("servo_enabled", default_value="false", description="启用串口舵机"),
        DeclareLaunchArgument("airpods_address", default_value="auto", description="已连接的蓝牙地址"),
        DeclareLaunchArgument("servo_port", default_value="/dev/ttyACM0", description="ESP32 串口"),
        DeclareLaunchArgument("servo_invert", default_value="false", description="反转舵机跟随方向"),
        DeclareLaunchArgument("yaw_range_deg", default_value="90.0", description="从正前方转到舵机端点的头部偏航"),
        DeclareLaunchArgument("base_odom_topic", default_value="", description="轮椅底盘的 nav_msgs/Odometry"),
        DeclareLaunchArgument("servo_joint_topic", default_value="", description="相机转轴实测的 sensor_msgs/JointState"),
        DeclareLaunchArgument("servo_joint_name", default_value="camera_yaw_joint", description="相机转轴关节名"),
        DeclareLaunchArgument("resolution", default_value="HD720", description="ZED 录制分辨率"),
        DeclareLaunchArgument("fps", default_value="30", description="ZED 帧率"),
        DeclareLaunchArgument("svo_path", default_value="", description="可选的 ZED 原生录制文件"),
    ]
    base_odom = ParameterValue(LaunchConfiguration("base_odom_topic"), value_type=str)
    return LaunchDescription(arguments + [
        Node(
            package="mousepods_ros", executable="airpods_node", output="screen",
            condition=IfCondition(LaunchConfiguration("launch_airpods")),
            parameters=[{
                "address": ParameterValue(LaunchConfiguration("airpods_address"), value_type=str),
                "yaw_range_deg": ParameterValue(LaunchConfiguration("yaw_range_deg"), value_type=float),
                "invert": ParameterValue(LaunchConfiguration("servo_invert"), value_type=bool),
                "base_odom_topic": base_odom,
            }],
        ),
        Node(
            package="mousepods_ros", executable="zed_stereo", output="screen",
            condition=IfCondition(LaunchConfiguration("launch_zed")),
            parameters=[{
                "resolution": ParameterValue(LaunchConfiguration("resolution"), value_type=str),
                "fps": ParameterValue(LaunchConfiguration("fps"), value_type=int),
                "svo_path": ParameterValue(LaunchConfiguration("svo_path"), value_type=str),
            }],
        ),
        Node(package="mousepods_ros", executable="stereo_sync", output="screen",
             parameters=[{
                 "base_odom_topic": base_odom,
                 "servo_joint_topic": ParameterValue(LaunchConfiguration("servo_joint_topic"), value_type=str),
                 "servo_joint_name": ParameterValue(LaunchConfiguration("servo_joint_name"), value_type=str),
             }]),
        Node(
            package="mousepods_ros", executable="servo_node", output="screen",
            condition=IfCondition(LaunchConfiguration("servo_enabled")),
            parameters=[{"port": ParameterValue(LaunchConfiguration("servo_port"), value_type=str)}],
        ),
    ])
