cmake_minimum_required(VERSION 3.8)
project(ctrl_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/ctrl_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# modelファイルのインストール
install(
  DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
