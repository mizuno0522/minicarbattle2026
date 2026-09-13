cmake_minimum_required(VERSION 3.8)
project(minicar_localization)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(minicar_msgs REQUIRED)

install(PROGRAMS
  scripts/mpu9250_node.py
  scripts/imu_filter_node.py
  scripts/odometry_node.py
  scripts/lap_counter.py
  scripts/madgwick.py
  scripts/accel_calib.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
