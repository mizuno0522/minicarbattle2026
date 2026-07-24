#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, Temperature
from ament_index_python.packages import get_package_share_directory
import smbus2
import math
import time
import yaml
import numpy as np
import os


class MPU9250Node(Node):
    def __init__(self):
        super().__init__('mpu9250')

        self.bus = smbus2.SMBus(1)
        self.addr_mpu = 0x68

        # --- MPU6500 初期化 ---
        self.bus.write_byte_data(self.addr_mpu, 0x6B, 0x00)  # wake
        self.bus.write_byte_data(self.addr_mpu, 0x1B, 0x00)  # gyro ±250
        self.bus.write_byte_data(self.addr_mpu, 0x1C, 0x00)  # accel ±2g

        # --- AK8963 初期化（内部 I2C） ---
        self.init_ak8963()

        # --- キャリブレーション読み込み ---
        pkg_share = get_package_share_directory('imu_node')
        calib_path = os.path.join(pkg_share, "config", "mag_calib.yaml")
        self.mag_offset = np.zeros(3)
        self.mag_softiron = np.eye(3)

        try:
            with open(calib_path, 'r') as f:
                calib = yaml.safe_load(f)
                self.mag_offset = np.array(calib['mag_offset'])
                self.mag_softiron = np.array(calib['mag_softiron_matrix'])
            self.get_logger().info(f'Loaded mag calibration from {calib_path}')
        except Exception as e:
            self.get_logger().warn(f'No valid mag calibration file: {e}')

        # --- Publisher ---
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.pub_mag = self.create_publisher(MagneticField, '/imu/mag', 10)
        self.pub_mag_raw = self.create_publisher(MagneticField, '/imu/mag_raw', 10)
        self.pub_temp = self.create_publisher(Temperature, '/imu/temp', 10)

        self.timer = self.create_timer(0.02, self.publish_data)

    # ============================================================
    #  内部 I2C を使った AK8963 初期化
    # ============================================================
    def init_ak8963(self):
        # Enable I2C master mode
        self.bus.write_byte_data(self.addr_mpu, 0x6A, 0x20)  # USER_CTRL: I2C_MST_EN
        self.bus.write_byte_data(self.addr_mpu, 0x24, 0x0D)  # I2C_MST_CTRL: 400kHz

        # Reset AK8963
        self.write_ak8963(0x0A, 0x00)
        time.sleep(0.01)

        # Fuse ROM access
        self.write_ak8963(0x0A, 0x0F)
        time.sleep(0.01)

        # Read ASA (sensitivity adjustment)
        self.ASAX = self.read_ak8963(0x10)
        self.ASAY = self.read_ak8963(0x11)
        self.ASAZ = self.read_ak8963(0x12)

        # Power down
        self.write_ak8963(0x0A, 0x00)
        time.sleep(0.01)

        # Continuous measurement mode 2 (100Hz)
        self.write_ak8963(0x0A, 0x16)
        time.sleep(0.01)

        # Configure MPU to read 7 bytes from AK8963
        self.bus.write_byte_data(self.addr_mpu, 0x25, 0x8C)  # I2C_SLV0_ADDR (read)
        self.bus.write_byte_data(self.addr_mpu, 0x26, 0x03)  # I2C_SLV0_REG
        self.bus.write_byte_data(self.addr_mpu, 0x27, 0x87)  # I2C_SLV0_CTRL (enable, 7 bytes)

    # ============================================================
    #  内部 I2C 経由で AK8963 に書き込み
    # ============================================================
    def write_ak8963(self, reg, data):
        self.bus.write_byte_data(self.addr_mpu, 0x25, 0x0C)  # write mode
        self.bus.write_byte_data(self.addr_mpu, 0x26, reg)
        self.bus.write_byte_data(self.addr_mpu, 0x63, data)  # I2C_SLV0_DO
        self.bus.write_byte_data(self.addr_mpu, 0x27, 0x81)  # enable, 1 byte
        time.sleep(0.01)

    # ============================================================
    #  内部 I2C 経由で AK8963 読み出し
    # ============================================================
    def read_ak8963(self, reg):
        self.bus.write_byte_data(self.addr_mpu, 0x25, 0x8C)  # read mode
        self.bus.write_byte_data(self.addr_mpu, 0x26, reg)
        self.bus.write_byte_data(self.addr_mpu, 0x27, 0x81)  # enable, 1 byte
        time.sleep(0.01)
        return self.bus.read_byte_data(self.addr_mpu, 0x49)

    # ============================================================
    #  磁気センサ読み出し（EXT_SENS_DATA）
    # ============================================================
    def read_mag(self):
        data = self.bus.read_i2c_block_data(self.addr_mpu, 0x49, 7)

        x = (data[1] << 8) | data[0]
        y = (data[3] << 8) | data[2]
        z = (data[5] << 8) | data[4]

        x = x - 65536 if x >= 0x8000 else x
        y = y - 65536 if y >= 0x8000 else y
        z = z - 65536 if z >= 0x8000 else z

        # sensitivity adjustment
        x *= ((self.ASAX - 128) / 256 + 1)
        y *= ((self.ASAY - 128) / 256 + 1)
        z *= ((self.ASAZ - 128) / 256 + 1)

        # μT → T
        return np.array([x, y, z]) * 0.6e-6

    # ============================================================
    #  メイン publish
    # ============================================================
    def read_word(self, addr, reg):
        high = self.bus.read_byte_data(addr, reg)
        low = self.bus.read_byte_data(addr, reg + 1)
        val = (high << 8) | low
        return val - 65536 if val >= 0x8000 else val
            
    def publish_data(self):
        now = self.get_clock().now().to_msg()

        # --- IMU ---
        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = "imu_link"

        accel_scale = 16384.0
        try:
            imu_msg.linear_acceleration.x = self.read_word(self.addr_mpu, 0x3B) / accel_scale * 9.80665
            imu_msg.linear_acceleration.y = self.read_word(self.addr_mpu, 0x3D) / accel_scale * 9.80665
            imu_msg.linear_acceleration.z = self.read_word(self.addr_mpu, 0x3F) / accel_scale * 9.80665

            gyro_scale = 131.0
            deg2rad = math.pi / 180.0
            imu_msg.angular_velocity.x = self.read_word(self.addr_mpu, 0x43) / gyro_scale * deg2rad
            imu_msg.angular_velocity.y = self.read_word(self.addr_mpu, 0x45) / gyro_scale * deg2rad
            imu_msg.angular_velocity.z = self.read_word(self.addr_mpu, 0x47) / gyro_scale * deg2rad

            self.pub_imu.publish(imu_msg)

            # --- Temperature ---
            temp_raw = self.read_word(self.addr_mpu, 0x41)
            temp_c = (temp_raw / 333.87) + 21.0
            temp_msg = Temperature()
            temp_msg.header.stamp = now
            temp_msg.header.frame_id = "imu_link"
            temp_msg.temperature = temp_c
            self.pub_temp.publish(temp_msg)
        except Exception as e:
            self.get_logger().warn(f"I2C read error: {e}")
            return None

        # --- Magnetometer ---
        mag = self.read_mag()

        # raw
        mag_raw_msg = MagneticField()
        mag_raw_msg.header.stamp = now
        mag_raw_msg.header.frame_id = "imu_link"
        mag_raw_msg.magnetic_field.x = mag[0]
        mag_raw_msg.magnetic_field.y = mag[1]
        mag_raw_msg.magnetic_field.z = mag[2]
        self.pub_mag_raw.publish(mag_raw_msg)

        # corrected
        mag_corr = self.mag_softiron.dot(mag - self.mag_offset)

        mag_msg = MagneticField()
        mag_msg.header.stamp = now
        mag_msg.header.frame_id = "imu_link"
        mag_msg.magnetic_field.x = mag_corr[0]
        mag_msg.magnetic_field.y = mag_corr[1]
        mag_msg.magnetic_field.z = mag_corr[2]
        self.pub_mag.publish(mag_msg)


def main():
    rclpy.init()
    node = MPU9250Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
