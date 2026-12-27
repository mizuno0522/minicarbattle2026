# USB の見分け (2026-12-27)。A1M8 も Nano も /dev/ttyUSB* になるので、番号ではなく /dev/serial/by-id の名前で決める。source して使う。
LIDAR_PORT=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
# Nano (FTDI)。A1M8 以外の USB シリアルが 1 つだけのときに限る。0 個・2 個以上は空 (取り違えない)
nano_port() {
  local p; p=$(ls /dev/serial/by-id/* 2>/dev/null | grep -v Silicon_Labs_CP2102)
  [ -n "$p" ] && [ "$(echo "$p" | wc -l)" = 1 ] && echo "$p"
}
check_ports() {
  [ -e "$LIDAR_PORT" ] || { echo "★ LiDAR (A1M8) の USB が無い (通信できるケーブルか・基板の緑の LED)"; return 1; }
  [ -n "$(nano_port)" ] || { echo "★ Nano の USB が見つからない (または 2 つ以上あって決められない)"; ls -l /dev/serial/by-id/ 2>/dev/null; return 1; }
}
