cmake_minimum_required(VERSION 3.8)
project(minicar_perception)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/lane_detector.py
  scripts/arrow_detector.py
  scripts/surface_estimator.py
  scripts/zone_estimator.py
  scripts/parking_detector.py
  scripts/opponent_detector.py
  scripts/bev.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
