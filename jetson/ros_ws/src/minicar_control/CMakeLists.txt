cmake_minimum_required(VERSION 3.8)
project(minicar_control)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/cmd_arbiter.py
  scripts/lane_follow_controller.py
  scripts/path_follow_controller.py
  scripts/wall_follow_controller.py
  scripts/recovery_controller.py
  scripts/turnaround_controller.py
  scripts/parking_controller.py
  scripts/overtake_controller.py
  scripts/mppi_controller.py
  scripts/mppi_core.py
  scripts/line_sight.py
  scripts/controller_base.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
