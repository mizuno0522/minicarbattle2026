cmake_minimum_required(VERSION 3.8)
project(minicar_teleop)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/joystick_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
