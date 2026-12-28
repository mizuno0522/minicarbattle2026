# ROS 2 Humble の sim 環境 (Apple Silicon Mac の Docker Desktop 用)
#
# 本番の PC / Jetson は jetson/scripts/install_sim_host.sh で作る。こちらは
# macOS では ROS 2 が動かないため、同じ構成を arm64 の Ubuntu 22.04 コンテナに
# 作って sim だけを回すためのもの。実機のセンサには触らない。
#
#   cd docker && docker compose build && docker compose run --rm sim
FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive

# install_sim_host.sh の「2. ROS 2 と依存パッケージ」と同じ構成。
# ros-humble-desktop (約 3GB) は入れず、sim に要る rviz2 と個別の依存だけにする。
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-rviz2 \
      ros-humble-py-trees ros-humble-py-trees-ros \
      ros-humble-cv-bridge ros-humble-vision-opencv \
      ros-humble-tf2-ros ros-humble-rplidar-ros \
      python3-colcon-common-extensions python3-rosdep \
      python3-numpy python3-opencv python3-scipy python3-yaml \
      python3-serial python3-smbus2 \
 && rm -rf /var/lib/apt/lists/*

# Unity 描画 (camera_backend:=unity) の中継。docs/unity_sim.md は ~/ros2_unity_ws に
# 置く手順だが、イメージに焼くので /opt/ros2_unity_ws に置く。
# ★ タグ v0.7.0 は ROS1 版。ROS2 版は main-ros2 ブランチ (中身は同じ 0.7.0)
RUN apt-get update && apt-get install -y --no-install-recommends git ca-certificates \
 && mkdir -p /opt/ros2_unity_ws/src \
 && git clone -q -b main-ros2 --depth 1 \
      https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git \
      /opt/ros2_unity_ws/src/ros_tcp_endpoint \
 && bash -c 'source /opt/ros/humble/setup.bash \
             && cd /opt/ros2_unity_ws && colcon build' \
 && rm -rf /opt/ros2_unity_ws/build /opt/ros2_unity_ws/log /var/lib/apt/lists/*

# ~/.local の pip (empy 4.x / numpy 2.x) を ROS に見せない。build.sh と同じ理由
ENV PYTHONNOUSERSITE=1
# DDS をコンテナ内だけに閉じる (Mac の他のネットワークに出さない)
ENV ROS_LOCALHOST_ONLY=1

RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo 'source /opt/ros2_unity_ws/install/setup.bash' >> /root/.bashrc \
 && echo '[ -f /ws/jetson/ros_ws/install/setup.bash ] && source /ws/jetson/ros_ws/install/setup.bash' >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

WORKDIR /ws
