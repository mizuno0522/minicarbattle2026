#!/usr/bin/env python3
"""go_stop の対話 (巻き尺の距離を聞く・Enter で発進) を sim で試す: pty で gostop_sim.sh を動かし、問いに答える"""
import os, pty, sys, time, re
D = os.path.dirname(os.path.abspath(__file__)); GF = os.path.join(D, '..', 'realcar_run', 'go_stop_gain.txt')
pid, fd = pty.fork()
if pid == 0:
    os.execvp('bash', ['bash', os.path.join(D, 'gostop_sim.sh'), 'pty'] + sys.argv[1:])
buf = b''; answered = 0; answers = [b'1.40\n', b'\n', b'\n']
log = open(os.path.join(D, 'gostop_pty.log'), 'wb'); t0 = time.time()
while time.time() - t0 < 160:
    try: c = os.read(fd, 4096)
    except OSError: break
    if not c: break
    log.write(c); log.flush(); buf += c
    while answered < 3 and (b'Enter' in buf):
        buf = buf.split(b'Enter', 1)[1]; time.sleep(1.0); os.write(fd, answers[answered]); answered += 1
os.waitpid(pid, 0)
