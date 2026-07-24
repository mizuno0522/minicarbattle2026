#!/bin/bash
# 走行開始 (スタート合図)
# レギュレーション上、走行制御は車載で完結させること。
# このコマンドはスタート時に 1 回だけ実行する。
ros2 topic pub -1 /run std_msgs/Bool "data: true"
