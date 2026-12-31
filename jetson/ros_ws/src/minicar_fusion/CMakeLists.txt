cmake_minimum_required(VERSION 3.8)
project(minicar_fusion)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/sensor_fusion.py
  scripts/fusion_ekf.py
  scripts/local_grid.py
  scripts/scan_match.py
  scripts/pose_confidence.py
  scripts/oncoming.py
  scripts/scan_deskew.py
  scripts/test_fusion.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
