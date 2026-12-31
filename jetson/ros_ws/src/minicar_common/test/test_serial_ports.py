import pathlib
import tempfile

from minicar_common.serial_ports import nano_port


def _try(names, port='auto'):
    with tempfile.TemporaryDirectory() as d:
        for n in names:
            (pathlib.Path(d) / n).touch()
        try:
            return pathlib.Path(nano_port(port, d + '/*')).name
        except RuntimeError:
            return None


LIDAR = 'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def test_nano_port():
    assert _try([LIDAR, 'usb-FTDI_FT232R-if00-port0']) == 'usb-FTDI_FT232R-if00-port0'
    assert _try([LIDAR]) is None                       # Nano が無いとき、LiDAR を開かない
    assert _try([LIDAR, 'usb-FTDI_a', 'usb-1a86_b']) is None
    assert _try([], '/dev/ttyUSB1') == 'ttyUSB1'       # 直接の指定はそのまま


if __name__ == '__main__':
    test_nano_port()
    print('ok')
