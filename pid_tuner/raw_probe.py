#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
逐路探针: 先发 P 让板子开始流, 然后每次只把上行通道切成 1 路, 看哪一路让板子停发。
用法: 先关掉 dbg_panel; 若一开始就 0 B/s, 复位板子再重跑。
      python raw_probe.py   [COM9] [460800]
"""
import sys, time
import serial
from serial.tools import list_ports

port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 460800

IDNAME = [(117, "ext.Out_Angle"), (111, "ext.Now_Angle"), (113, "ext.Now_Speed"),
          (115, "ext.Out_Current"), (119, "dbg_ext_dist_now"),
          (118, "lift.Out_Angle"), (112, "lift.Now_Angle"), (114, "lift.Now_Speed"),
          (116, "lift.Out_Current"), (120, "dbg_lift_dist_now")]

print("可用串口:", [p.device for p in list_ports.comports()])
ser = serial.Serial(port, baud, timeout=0.05)
print("打开 %s @ %d\n" % (port, baud))


def watch(tag, secs):
    t0 = time.time(); n = 0; total = 0; last = t0
    while time.time() - t0 < secs:
        c = ser.in_waiting
        if c:
            d = ser.read(c); n += len(d); total += len(d)
        else:
            time.sleep(0.004)
        if time.time() - last >= 0.5:
            print("   [%-18s] %6.0f B/s" % (tag, n / (time.time() - last)))
            n = 0; last = time.time()
    return total


ser.write(b"P\n"); print(">>> P (让板子开始流)")
watch("P", 2)

for i, nm in IDNAME:
    ser.write(("R %d\n" % i).encode()); print(">>> R %d  (%s)" % (i, nm))
    if watch("R %d" % i, 1.5) == 0:
        print("\n!!! 板子停发在 id=%d (%s) —— 就是这一路有问题" % (i, nm))
        break
else:
    print("\n全部 10 路单独切换都正常 -> 不是单路问题, 可能是同时切多路/顺序问题")

ser.close()
