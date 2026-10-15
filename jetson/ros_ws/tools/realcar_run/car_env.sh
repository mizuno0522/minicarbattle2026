# 車の中の ROS の環境 (2026-10-15)。走行に使うスクリプトの先頭で source する。
# 車の中 = ドメイン 52・ループバックだけ (cyclonedds_car.xml)。無線 LAN が切れても・アドレスが変わっても車の中の通信は止まらない。
# PC (ドメイン 42) とは net_bridge.py (見張り net_watch.py) だけがつなぐ。PC 側の設定は変えない。
export ROS_DOMAIN_ID=${CAR_DOMAIN:-52} ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/jetson/ros_ws/scratchpad/realcar_run/cyclonedds_car.xml
