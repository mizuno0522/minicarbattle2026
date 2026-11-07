#!/usr/bin/env python3
"""録画のときだけ RViz を見えるように。usage: winstack.py lower|raise|iconify|restore <win id>"""
import ctypes,sys,time
x=ctypes.cdll.LoadLibrary('libX11.so.6'); x.XOpenDisplay.restype=ctypes.c_void_p
d=ctypes.c_void_p(x.XOpenDisplay(None)); w=ctypes.c_ulong(int(sys.argv[2],16)); op=sys.argv[1]
if op=='lower': x.XLowerWindow(d,w)
elif op=='raise': x.XRaiseWindow(d,w)
elif op=='iconify': x.XIconifyWindow(d,w,ctypes.c_int(0))
elif op=='restore': x.XMapRaised(d,w)
x.XFlush(d); time.sleep(0.5)
