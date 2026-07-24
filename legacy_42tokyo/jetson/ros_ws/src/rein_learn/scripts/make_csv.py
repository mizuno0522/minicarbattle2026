#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import csv
import os
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist, Quaternion


def read_mcap_to_csv(bag_path, out_csv):

    storage_options = StorageOptions(
        uri=bag_path,
        storage_id="mcap"
    )

    converter_options = ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )

    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    # 最新値を保持
    sonar = {
        "front_center": None,
        "front_left": None,
        "front_right": None,
        "side_left": None,
        "side_right": None,
    }
    imu_q = Quaternion()
    cmd = Twist()

    # CSV 出力
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    f = open(out_csv, "w", newline="")
    writer = csv.writer(f)

    writer.writerow([
        "timestamp",
        "front_center",
        "front_left",
        "front_right",
        "side_left",
        "side_right",
        "imu_x",
        "imu_y",
        "imu_z",
        "imu_w",
        "cmd_linear_x",
        "cmd_angular_z"
    ])

    while reader.has_next():
        (topic, data, t) = reader.read_next()
        timestamp = t * 1e-9  # nanosec → sec

        # sonar
        if topic.startswith("/sonar/"):
            msg = deserialize_message(data, Range)
            name = topic.split("/")[-1]
            sonar[name] = msg.range

        # cmd_vel
        elif topic == "/cmd_vel":
            cmd = deserialize_message(data, Twist)

        # imu
        elif topic == "/imu/orientation":
            imu_q = deserialize_message(data, Quaternion)

        # sonar が揃っていない場合はスキップ
        if any(v is None for v in sonar.values()):
            continue

        row = [
            timestamp,
            sonar["front_center"],
            sonar["front_left"],
            sonar["front_right"],
            sonar["side_left"],
            sonar["side_right"],
            imu_q.x,
            imu_q.y,
            imu_q.z,
            imu_q.w,
            cmd.linear.x,
            cmd.angular.z
        ]

        writer.writerow(row)

    f.close()
    print(f"CSV saved to: {out_csv}")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", help="path to mcap bag file")
    parser.add_argument("--out", default="models/bag_dataset.csv")
    args = parser.parse_args()

    read_mcap_to_csv(args.bag, args.out)
