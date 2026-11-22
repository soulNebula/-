#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""让自检固件保持某个电机状态一段时间，方便用万用表量各点电压。
用法: python hold_drive.py COM30 f 50 180
     参数: 端口 模式(f/b/l/r) 占空比(0-100) 持续秒数
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM30"
MODE = sys.argv[2] if len(sys.argv) > 2 else "f"
DUTY = int(sys.argv[3]) if len(sys.argv) > 3 else 50
SECS = float(sys.argv[4]) if len(sys.argv) > 4 else 180.0

time.sleep(5)
s = serial.Serial(PORT, 115200, timeout=0.2)
digit = bytes([ord("0") + max(0, min(9, DUTY // 10))])
s.write(digit)
time.sleep(0.05)
s.write(MODE.encode())
print(f"motor mode={MODE} duty={DUTY}% for {SECS:.0f}s", flush=True)
time.sleep(SECS)
s.write(b"s")
print("stopped", flush=True)
s.close()
