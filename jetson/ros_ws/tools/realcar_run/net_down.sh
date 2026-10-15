#!/bin/bash
# PC との橋を止める (車の走行には影響しない)
pkill -TERM -f 'realcar_run/[n]et_watch.py'; sleep 3; pkill -KILL -f 'realcar_run/[n]et_bridge.py'; echo 止めた
