cmake_minimum_required(VERSION 3.5)
project(odometry)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/odometry.py
    scripts/odom_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
