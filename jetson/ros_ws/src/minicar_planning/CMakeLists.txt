cmake_minimum_required(VERSION 3.8)
project(minicar_planning)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/local_planner.py
  scripts/route_guide.py
  scripts/opening_select.py
  scripts/overtake_gate.py
  scripts/path_search.py
  scripts/test_planner.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
