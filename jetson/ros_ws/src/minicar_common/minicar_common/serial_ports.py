"""USB シリアルの見分け。A1M8 も Nano も /dev/ttyUSB* になり、番号はつなぐ順で入れ替わるので、/dev/serial/by-id の名前で決める。
tools/realcar_run/ports.sh の nano_port と同じ決め方。"""
import glob

LIDAR_MARK = 'Silicon_Labs_CP2102'       # A1M8 の変換基板


def nano_port(port='auto', pattern='/dev/serial/by-id/*'):
    """'auto' なら A1M8 以外の USB シリアル。1 つに決められないときは RuntimeError (LiDAR を開かない)。"""
    if port and port != 'auto':
        return port
    found = [p for p in sorted(glob.glob(pattern)) if LIDAR_MARK not in p]
    if len(found) != 1:
        raise RuntimeError(f'Nano の USB を決められない (A1M8 以外の USB シリアルが {len(found)} 個)')
    return found[0]
