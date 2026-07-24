cmake_minimum_required(VERSION 3.5)
project(map_srv)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(nav_msgs REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/map_srv.py
    scripts/track_visualizer.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# mapファイルのインストール
install(
  DIRECTORY map
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
