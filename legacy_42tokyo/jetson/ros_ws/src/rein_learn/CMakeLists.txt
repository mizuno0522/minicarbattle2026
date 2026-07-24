cmake_minimum_required(VERSION 3.5)
project(rein_learn)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

install(
  PROGRAMS
    scripts/rl_env.py
    scripts/train_ppo.py
    scripts/eval_ppo.py
    scripts/rein_learn.py
    scripts/pd_controller.py
    scripts/collect_pd_data.py
    scripts/bc_train.py
    scripts/train_ppo_from_bc.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY model
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
