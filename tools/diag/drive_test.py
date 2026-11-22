#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""延时后通过串口让自检固件反复驱动电机，方便人工观察轮子/量电压。
用法: python drive_test.py COM30 15 60
     参数: 端口 等待秒数 测试秒数
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM30"
WAIT = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
DUR = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0

print(f"等待 {WAIT:.0f}s 后开始，持续 {DUR:.0f}s ...", flush=True)
time.sleep(WAIT)

s = serial.Serial(PORT, 115200, timeout=0.2)
print("开始：40% 占空比 前进2s / 停1s / 后退2s / 停1s，循环", flush=True)
t0 = time.time()
i = 0
try:
    while time.time() - t0 < DUR:
        i += 1
        s.write(b"4")          # duty = 40%
        time.sleep(0.05)
        s.write(b"f")
        time.sleep(2.0)
        s.write(b"s")
        time.sleep(1.0)
        s.write(b"b")
        time.sleep(2.0)
        s.write(b"s")
        time.sleep(1.0)
        print(f"cycle {i} done", flush=True)
finally:
    s.write(b"s")
    s.close()
    print("测试结束，已停车", flush=True)
