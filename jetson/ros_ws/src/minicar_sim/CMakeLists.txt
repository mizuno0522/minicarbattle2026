cmake_minimum_required(VERSION 3.8)
project(minicar_sim)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/vehicle_sim.py
  scripts/vehicle_sim_race.py
  scripts/ghost_replay.py
  scripts/sim_viz.py
  scripts/course.py
  scripts/race_pace.py
  scripts/make_bev_sim.py
  scripts/bench_eval.py
  scripts/benchmark.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
