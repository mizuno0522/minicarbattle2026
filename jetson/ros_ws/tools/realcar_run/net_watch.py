#!/usr/bin/env python3
"""net_bridge.py の見張り役。橋が落ちた・網のアドレスが変わった・橋が作り直しを頼んだ (終了 3) ときに、橋だけを作り直す。
走行スタックには触らない (車の中はループバックだけなので、網の出入りで止まらない)。2026-10-15

usage: net_watch.py [--ignore lo,docker0,l4tbr0] [--settle 2] [-- net_bridge.py の引数...]
  アドレスは `ip -4 -o addr` を 1 s ごとに見る。LiDAR の有線 (enP8p1s0, 192.168.0.15) は固定なので、変わっても橋には関係ないが、
  含めておいても害はない (変わらない)。
"""
import argparse, os, signal, subprocess, sys, time

S = os.path.dirname(os.path.abspath(__file__))


def addrs(ignore):
    try:
        out = subprocess.run(['ip', '-4', '-o', 'addr'], capture_output=True, text=True, timeout=3).stdout
    except Exception:
        return None
    r = set()
    for ln in out.splitlines():
        f = ln.split()
        if len(f) >= 4 and f[1] not in ignore:
            r.add(f'{f[1]}={f[3]}')
    return frozenset(r)


def log(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ignore', default='lo,docker0,l4tbr0')
    ap.add_argument('--settle', type=float, default=2.0, help='アドレスが変わってから作り直すまで待つ秒 (DHCP の揺れをまとめる)')
    ap.add_argument('rest', nargs=argparse.REMAINDER)
    a = ap.parse_args()
    ignore = set(a.ignore.split(','))
    rest = [x for x in a.rest if x != '--']
    cmd = [sys.executable, '-u', os.path.join(S, 'net_bridge.py')] + rest
    child = None
    stop = [False]

    def kill_child():
        if child and child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(2)
            except Exception:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except Exception:
                    pass

    def on_sig(*_):
        stop[0] = True
    signal.signal(signal.SIGTERM, on_sig)
    signal.signal(signal.SIGINT, on_sig)

    cur = addrs(ignore)
    pending = None   # アドレスが変わった時刻
    backoff = 1.0
    n_restart = 0
    while not stop[0]:
        if child is None or child.poll() is not None:
            if child is not None:
                rc = child.returncode
                log(f'橋が終わった (終了 {rc}) → {backoff:.0f} s 後に作り直す')
                time.sleep(backoff)
                backoff = min(backoff * 2, 10.0) if rc not in (0, 3) else 1.0
            log(f'橋を起動 (アドレス {sorted(cur) if cur else "なし"})')
            child = subprocess.Popen(cmd, start_new_session=True)
            n_restart += 1
            t_start = time.monotonic()
        now = addrs(ignore)
        if now is not None and now != cur:
            if pending is None:
                log(f'網のアドレスが変わった: {sorted(cur) if cur else "なし"} → {sorted(now) if now else "なし"}')
            pending = time.monotonic()
            cur = now
        if pending is not None and time.monotonic() - pending >= a.settle:
            log('アドレスが落ち着いた → 橋を作り直す')
            pending = None
            kill_child()
            child = None
            backoff = 1.0
            continue
        if child is not None and child.poll() is None and time.monotonic() - t_start > 30:
            backoff = 1.0
        time.sleep(1.0)
    kill_child()
    log(f'見張りを終える (橋の起動 {n_restart} 回)')


if __name__ == '__main__':
    main()
