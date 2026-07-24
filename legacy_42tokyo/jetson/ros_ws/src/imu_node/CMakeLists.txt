cmake_minimum_required(VERSION 3.5)
project(imu_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)

# 必要なROS2パッケージ
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 実行可能スクリプトのインストール
install(PROGRAMS
  scripts/mpu6050.py
  scripts/mpu9250.py
  scripts/calibration.py
  scripts/make_param.py
  scripts/imu_node.py
  scripts/madgwick.py
  scripts/imu_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

# パッケージ登録
ament_package()
