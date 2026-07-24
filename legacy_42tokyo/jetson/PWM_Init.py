import smbus2

# --- I2C設定 ---
# JetsonのI2Cバス番号。使用するピンによって変更してください。
I2C_BUS = 1

# I2Cスレーブデバイスのアドレス
DEVICE_ADDRESS = 0x40

# smbus2オブジェクトの作成
try:
    bus = smbus2.SMBus(I2C_BUS)
    bus.write_byte_data(DEVICE_ADDRESS, 0xFE, 0x6A)
    bus.write_byte_data(DEVICE_ADDRESS, 0x08, 0x64)
    bus.write_byte_data(DEVICE_ADDRESS, 0x09, 0x01)
    bus.write_byte_data(DEVICE_ADDRESS, 0x0C, 0xA0)
    bus.write_byte_data(DEVICE_ADDRESS, 0x0D, 0x01)
    bus.write_byte_data(DEVICE_ADDRESS, 0x00, 0x01)
except FileNotFoundError:
    exit()
