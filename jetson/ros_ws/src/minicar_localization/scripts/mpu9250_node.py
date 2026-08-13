#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MPU-9250 (MPU6500 + AK8963) ドライバノード。Jetson の I2C バスに直結する想定。

旧実装からの変更点:
  - レジスタをまとめて 1 回のバースト読み出しにした (I2C トランザクション 14→1)。
    旧実装は 1 軸ごとに 2 回 read_byte_data を呼んでおり、
    50Hz でも I2C 帯域を無駄に使っていたうえ軸間の時刻ズレが生じていた。
  - DLPF (デジタルローパス) を有効化。でこぼこ道(⑦)の振動でジャイロが
    エイリアシングするのを防ぐ。
  - 静止時のジャイロバイアス自動推定を追加。
    ヨー角のドリフトは周回判定に直結するため重要。

Publish:
  /imu/data_raw   sensor_msgs/Imu           (バイアス補正済みジャイロ + 加速度)
  /imu/mag        sensor_msgs/MagneticField (較正済み)
  /imu/mag_raw    sensor_msgs/MagneticField
  /imu/temp       sensor_msgs/Temperature
"""

import math
import os
import time

import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, Temperature
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory

import smbus2


# --- MPU6500 レジスタ ---
REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_CONFIG2 = 0x1D
REG_I2C_MST_CTRL = 0x24
REG_I2C_SLV0_ADDR = 0x25
REG_I2C_SLV0_REG = 0x26
REG_I2C_SLV0_CTRL = 0x27
REG_ACCEL_XOUT_H = 0x3B
REG_EXT_SENS_DATA_00 = 0x49
REG_I2C_SLV0_DO = 0x63
REG_USER_CTRL = 0x6A
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I = 0x75

AK8963_ADDR = 0x0C

GRAVITY = 9.80665


def to_int16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v >= 0x8000 else v


class MPU9250Node(Node):

    def __init__(self):
        super().__init__('mpu9250_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x68)
        self.declare_parameter('rate_hz', 100.0)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('gyro_range_dps', 500)     # 250/500/1000/2000
        self.declare_parameter('accel_range_g', 4)        # 2/4/8/16
        self.declare_parameter('dlpf_cfg', 3)             # 3 = 41Hz
        self.declare_parameter('enable_magnetometer', True)
        self.declare_parameter('calibration_file', 'mag_calib.yaml')
        self.declare_parameter('gyro_bias_samples', 400)
        # 読み出し失敗がこの回数続いたら掴み直す (100Hz なら約 0.5 秒)
        self.declare_parameter('read_fail_limit', 50)
        self.declare_parameter('still_gyro_threshold', 0.02)   # rad/s
        self.declare_parameter('still_accel_threshold', 0.35)  # m/s^2

        p = self.get_parameter
        self.addr = int(p('i2c_address').value)
        self.frame_id = p('frame_id').value
        self.rate = float(p('rate_hz').value)
        self.use_mag = bool(p('enable_magnetometer').value)
        self.bias_samples = int(p('gyro_bias_samples').value)
        self.still_g_th = float(p('still_gyro_threshold').value)
        self.still_a_th = float(p('still_accel_threshold').value)

        # enable_magnetometer は再接続のたびに読み直したいので、
        # 「設定値」と「今回実際に使えているか」を分けて持つ。
        self.use_mag_param = self.use_mag
        self.use_mag = False

        # --- センサ接続 ---
        # IMU が繋がっていなくてもノードは死なせない。以前は __init__ の
        # _configure が OSError を投げてプロセスごと落ちていた (実測:
        # Errno 121 Remote I/O error)。会場で接触不良が起きただけで自己位置が
        # 丸ごと消えることになるので、LiDAR と同じく「大きく警告して起動は続行し、
        # 裏で再接続を試み続ける」にする。
        self.i2c_bus_no = int(p('i2c_bus').value)
        self.read_fail_limit = int(p('read_fail_limit').value)
        self._read_fail = 0
        self.bus = None
        self.ready = False
        self.gyro_scale = 1.0
        self.accel_scale = 1.0
        self.asa = np.ones(3)

        self.mag_offset = np.zeros(3)
        self.mag_softiron = np.eye(3)
        self._load_mag_calib(p('calibration_file').value)

        # --- ジャイロバイアス推定 ---
        self.gyro_bias = np.zeros(3)
        self.bias_buf = []
        self.bias_ready = False

        # --- Publisher ---
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 20)
        self.pub_mag = self.create_publisher(MagneticField, '/imu/mag', 10)
        self.pub_mag_raw = self.create_publisher(MagneticField, '/imu/mag_raw', 10)
        self.pub_temp = self.create_publisher(Temperature, '/imu/temp', 5)
        self.pub_still = self.create_publisher(Bool, '/imu/is_still', 10)

        self.create_subscription(Bool, '/imu/recalibrate', self.cb_recalib, 10)

        self.pub_health = self.create_publisher(Bool, '/imu/ok', 10)

        self.create_timer(1.0 / self.rate, self.tick)
        self._mag_div = 0

        # 初回接続。失敗しても起動は続け、2 秒ごとに再接続を試す。
        self._connect_banner_shown = False
        self._try_connect(first=True)
        self.create_timer(2.0, self._reconnect_tick)

        self.get_logger().info(
            f"MPU9250Node started ({self.rate:.0f}Hz)。"
            f"静止させたまま {self.bias_samples} サンプル分ジャイロバイアスを推定します。"
        )

    # =================================================================
    def _close_bus(self):
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:       # noqa: BLE001
                pass
            self.bus = None

    def _try_connect(self, first=False):
        """I2C を開いて MPU9250 を初期化する。成功したら True。

        失敗してもノードは生かしたまま False を返す。復帰したときに
        バイアス推定をやり直せるよう、成功時に推定状態を初期化する。
        """
        p = self.get_parameter
        try:
            if self.bus is None:
                self.bus = smbus2.SMBus(self.i2c_bus_no)
            self.gyro_scale, self.accel_scale = self._configure(
                int(p('gyro_range_dps').value),
                int(p('accel_range_g').value),
                int(p('dlpf_cfg').value),
            )
        except Exception as e:      # noqa: BLE001
            self._close_bus()
            self.ready = False
            if first and not self._connect_banner_shown:
                self._connect_banner_shown = True
                self.get_logger().error(
                    '\n'
                    '*********************************************************\n'
                    f'★ IMU (MPU-9250) に繋がりません: {e}\n'
                    f'   i2c-{self.i2c_bus_no} / アドレス 0x{self.addr:02X}\n'
                    '   起動は続行し、2 秒ごとに再接続を試みます。\n'
                    '   復帰するまでヨー角は車輪オドメトリ頼りになります。\n'
                    '   確認: sudo i2cdetect -y -r 1  (0x68 が見えるか)\n'
                    '*********************************************************')
            else:
                self.get_logger().warn(f"IMU 再接続できません: {e}",
                                       throttle_duration_sec=10.0)
            return False

        # --- 地磁気 (失敗しても IMU 本体は使う) ---
        self.asa = np.ones(3)
        self.use_mag = self.use_mag_param
        if self.use_mag:
            try:
                self._init_ak8963()
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"AK8963 初期化失敗: {e} → 地磁気を無効化")
                self.use_mag = False

        # 一度落ちた後の復帰では、掴み直したセンサでバイアスを取り直す。
        self.gyro_bias = np.zeros(3)
        self.bias_buf = []
        self.bias_ready = False
        self.ready = True
        self.get_logger().info(
            f"IMU 接続{'' if first else '復帰'} (mag={self.use_mag})。"
            f"静止させたまま {self.bias_samples} サンプル分バイアスを取り直します。")
        return True

    def _reconnect_tick(self):
        m = Bool()
        m.data = bool(self.ready)
        self.pub_health.publish(m)
        if not self.ready:
            self._try_connect()

    # =================================================================
    def _configure(self, gyro_dps, accel_g, dlpf):
        who = self.bus.read_byte_data(self.addr, REG_WHO_AM_I)
        self.get_logger().info(f"WHO_AM_I = 0x{who:02X}")

        self.bus.write_byte_data(self.addr, REG_PWR_MGMT_1, 0x80)  # reset
        time.sleep(0.1)
        self.bus.write_byte_data(self.addr, REG_PWR_MGMT_1, 0x01)  # PLL(gyro X)
        time.sleep(0.01)

        # DLPF: でこぼこ道の振動によるエイリアシング防止
        self.bus.write_byte_data(self.addr, REG_CONFIG, dlpf & 0x07)
        self.bus.write_byte_data(self.addr, REG_ACCEL_CONFIG2, dlpf & 0x07)
        self.bus.write_byte_data(self.addr, REG_SMPLRT_DIV, 0x00)  # 1kHz / (1+0)

        gyro_map = {250: (0x00, 131.0), 500: (0x08, 65.5),
                    1000: (0x10, 32.8), 2000: (0x18, 16.4)}
        accel_map = {2: (0x00, 16384.0), 4: (0x08, 8192.0),
                     8: (0x10, 4096.0), 16: (0x18, 2048.0)}

        g_cfg, g_lsb = gyro_map.get(gyro_dps, gyro_map[500])
        a_cfg, a_lsb = accel_map.get(accel_g, accel_map[4])

        self.bus.write_byte_data(self.addr, REG_GYRO_CONFIG, g_cfg)
        self.bus.write_byte_data(self.addr, REG_ACCEL_CONFIG, a_cfg)
        time.sleep(0.02)
        return g_lsb, a_lsb

    def _write_ak(self, reg, data):
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_ADDR, AK8963_ADDR)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_REG, reg)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_DO, data)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_CTRL, 0x81)
        time.sleep(0.012)

    def _read_ak(self, reg):
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_ADDR, AK8963_ADDR | 0x80)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_REG, reg)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_CTRL, 0x81)
        time.sleep(0.012)
        return self.bus.read_byte_data(self.addr, REG_EXT_SENS_DATA_00)

    def _init_ak8963(self):
        self.bus.write_byte_data(self.addr, REG_USER_CTRL, 0x20)      # I2C_MST_EN
        self.bus.write_byte_data(self.addr, REG_I2C_MST_CTRL, 0x0D)   # 400kHz
        time.sleep(0.01)

        self._write_ak(0x0A, 0x00)          # power down
        self._write_ak(0x0A, 0x0F)          # Fuse ROM
        asax = self._read_ak(0x10)
        asay = self._read_ak(0x11)
        asaz = self._read_ak(0x12)
        self.asa = np.array([(v - 128) / 256.0 + 1.0 for v in (asax, asay, asaz)])
        self._write_ak(0x0A, 0x00)
        self._write_ak(0x0A, 0x16)          # 16bit, continuous mode 2 (100Hz)

        # ST1(0x02) から 8 バイト連続読み出し (ST1 + XYZ + ST2)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_ADDR, AK8963_ADDR | 0x80)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_REG, 0x02)
        self.bus.write_byte_data(self.addr, REG_I2C_SLV0_CTRL, 0x88)
        self.get_logger().info(f"AK8963 ASA = {self.asa}")

    def _load_mag_calib(self, fname):
        try:
            share = get_package_share_directory('minicar_localization')
            path = os.path.join(share, 'config', fname)
            with open(path, 'r') as f:
                c = yaml.safe_load(f)
            self.mag_offset = np.array(c['mag_offset'], dtype=float)
            self.mag_softiron = np.array(c['mag_softiron_matrix'], dtype=float)
            self.get_logger().info(f"地磁気較正読込: {path}")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"地磁気較正なし ({e})")

    # =================================================================
    def cb_recalib(self, msg: Bool):
        if msg.data:
            self.bias_buf = []
            self.bias_ready = False
            self.get_logger().info("ジャイロバイアスを再推定します (静止させてください)")

    def tick(self):
        if not self.ready:
            return
        now = self.get_clock().now().to_msg()

        try:
            # ACCEL_XOUT_H から 14 バイト一括読み出し
            # (accel x3, temp, gyro x3)
            raw = self.bus.read_i2c_block_data(self.addr, REG_ACCEL_XOUT_H, 14)
        except Exception as e:  # noqa: BLE001
            self._read_fail += 1
            self.get_logger().warn(f"I2C 読み出し失敗: {e}",
                                   throttle_duration_sec=2.0)
            # 走行中に抜けた / 電源が飛んだ場合は掴み直さないと戻らない。
            # 読み出し失敗を数え、続くようなら再接続側へ回す。
            if self._read_fail >= self.read_fail_limit:
                self.get_logger().error(
                    f"IMU の読み出しが {self._read_fail} 回続けて失敗 → 再接続します")
                self._close_bus()
                self.ready = False
            return
        self._read_fail = 0

        ax = to_int16(raw[0], raw[1]) / self.accel_scale * GRAVITY
        ay = to_int16(raw[2], raw[3]) / self.accel_scale * GRAVITY
        az = to_int16(raw[4], raw[5]) / self.accel_scale * GRAVITY
        temp_c = to_int16(raw[6], raw[7]) / 333.87 + 21.0
        d2r = math.pi / 180.0
        gx = to_int16(raw[8], raw[9]) / self.gyro_scale * d2r
        gy = to_int16(raw[10], raw[11]) / self.gyro_scale * d2r
        gz = to_int16(raw[12], raw[13]) / self.gyro_scale * d2r

        gyro = np.array([gx, gy, gz])
        accel = np.array([ax, ay, az])

        # --- 静止判定 ---
        a_norm_err = abs(np.linalg.norm(accel) - GRAVITY)
        is_still = (np.max(np.abs(gyro - self.gyro_bias)) < self.still_g_th
                    and a_norm_err < self.still_a_th)

        # --- ジャイロバイアス推定 (起動時 + 静止中の緩やかな追従) ---
        if not self.bias_ready:
            if is_still or len(self.bias_buf) == 0:
                self.bias_buf.append(gyro)
            if len(self.bias_buf) >= self.bias_samples:
                self.gyro_bias = np.mean(np.array(self.bias_buf), axis=0)
                self.bias_ready = True
                self.get_logger().info(
                    f"ジャイロバイアス確定: {np.round(self.gyro_bias, 5)} rad/s"
                )
        elif is_still:
            # 温度ドリフト追従 (時定数 ~30s @100Hz)
            self.gyro_bias += 0.0003 * (gyro - self.gyro_bias)

        gyro_c = gyro - self.gyro_bias

        msg = Imu()
        msg.header.stamp = now
        msg.header.frame_id = self.frame_id
        msg.linear_acceleration.x = float(accel[0])
        msg.linear_acceleration.y = float(accel[1])
        msg.linear_acceleration.z = float(accel[2])
        msg.angular_velocity.x = float(gyro_c[0])
        msg.angular_velocity.y = float(gyro_c[1])
        msg.angular_velocity.z = float(gyro_c[2])
        # orientation は imu_filter_node が埋める
        msg.orientation_covariance[0] = -1.0
        self.pub_imu.publish(msg)

        still = Bool()
        still.data = bool(is_still)
        self.pub_still.publish(still)

        # 温度は 1Hz で十分
        self._mag_div += 1
        if self._mag_div % max(1, int(self.rate)) == 0:
            t = Temperature()
            t.header.stamp = now
            t.header.frame_id = self.frame_id
            t.temperature = float(temp_c)
            self.pub_temp.publish(t)

        if self.use_mag:
            self._publish_mag(now)

    def _publish_mag(self, now):
        try:
            d = self.bus.read_i2c_block_data(self.addr, REG_EXT_SENS_DATA_00, 8)
        except Exception:  # noqa: BLE001
            return

        st1, st2 = d[0], d[7]
        if not (st1 & 0x01):      # DRDY
            return
        if st2 & 0x08:            # HOFL: 磁気オーバーフロー → 値は無効
            return

        # AK8963 はリトルエンディアン
        mx = to_int16(d[2], d[1]) * self.asa[0]
        my = to_int16(d[4], d[3]) * self.asa[1]
        mz = to_int16(d[6], d[5]) * self.asa[2]

        # 16bit 出力の分解能 0.15 uT/LSB → T
        mag = np.array([mx, my, mz]) * 0.15e-6

        raw_msg = MagneticField()
        raw_msg.header.stamp = now
        raw_msg.header.frame_id = self.frame_id
        raw_msg.magnetic_field.x = float(mag[0])
        raw_msg.magnetic_field.y = float(mag[1])
        raw_msg.magnetic_field.z = float(mag[2])
        self.pub_mag_raw.publish(raw_msg)

        corr = self.mag_softiron.dot(mag - self.mag_offset)
        c_msg = MagneticField()
        c_msg.header = raw_msg.header
        c_msg.magnetic_field.x = float(corr[0])
        c_msg.magnetic_field.y = float(corr[1])
        c_msg.magnetic_field.z = float(corr[2])
        self.pub_mag.publish(c_msg)


def main(args=None):
    rclpy.init(args=args)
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
