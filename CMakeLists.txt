cmake_minimum_required(VERSION 3.5)
project(mousepods_ros)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HeadMotion.msg"
  "msg/FrameMotion.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

foreach(node airpods_node zed_stereo stereo_sync)
  install(PROGRAMS "ros2/${node}.py" DESTINATION "lib/${PROJECT_NAME}" RENAME "${node}")
endforeach()

# 将现有蓝牙与串口实现按原来的目录关系安装，命令行入口继续共用这些源码。
install(PROGRAMS desktop/servo_ros2.py DESTINATION "lib/${PROJECT_NAME}" RENAME servo_node)
install(FILES stream_airpods.py desktop/servo_airpods.py desktop/servo_serial.py
  ros2/motion_math.py DESTINATION "lib/${PROJECT_NAME}")
install(DIRECTORY upstream/ DESTINATION "lib/${PROJECT_NAME}/upstream"
  FILES_MATCHING PATTERN "*.py" PATTERN "*.json" PATTERN "LICENSE" PATTERN "NOTICE"
  PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY launch DESTINATION "share/${PROJECT_NAME}")

ament_export_dependencies(rosidl_default_runtime)
ament_package()
