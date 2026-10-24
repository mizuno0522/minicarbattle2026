#!/bin/bash
# コンテナの入口。ros:humble の ros_entrypoint.sh は /opt/ros/humble しか
# source しないので、ここで残りも揃える。
#   ★ bash -lc は /root/.bashrc を読まない (読むのは /etc/profile 系)。
#     bashrc だけに書くと `docker compose run sim bash -lc ...` で
#     ros_tcp_endpoint やワークスペースが見えなくなる。
# `docker compose exec` は entrypoint を通らないので、.bashrc 側にも同じ
# source を置いてある (Dockerfile)。
#
# set -e は使わない。ワークスペース未ビルドのときに source を飛ばすだけで
# 落ちてほしくないため。
source /opt/ros/humble/setup.bash
if [ -f /opt/ros2_unity_ws/install/setup.bash ]; then
  source /opt/ros2_unity_ws/install/setup.bash
fi
if [ -f /ws/jetson/ros_ws/install/setup.bash ]; then
  source /ws/jetson/ros_ws/install/setup.bash
fi
exec "$@"
