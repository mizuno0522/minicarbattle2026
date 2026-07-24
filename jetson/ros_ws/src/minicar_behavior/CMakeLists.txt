cmake_minimum_required(VERSION 3.8)
project(minicar_behavior)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/behavior_tree_node.py
  scripts/race_manager.py
  scripts/bt_context.py
  scripts/bt_behaviors.py
  scripts/race_tree.py
  scripts/controller_names.py
  scripts/test_tree.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
