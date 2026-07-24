cmake_minimum_required(VERSION 3.5)
project(usb_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/usb_node.py
    scripts/sonar_sim.py
    scripts/vehicle_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
