#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""后台监听 COM30，记录 diag 固件输出，重点记录 PA15 的每次跳变。
用法: python live_monitor.py COM30 600
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM30"
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
LOG = "live.log"

s = serial.Serial(PORT, 115200, timeout=0.2)
t0 = time.time()
prev = None
start = time.strftime("%H:%M:%S")
with open(LOG, "a", buffering=1, encoding="utf-8") as f:
    f.write(f"===== monitor start {start} ({SECS:.0f}s) =====\n")
    while time.time() - t0 < SECS:
        raw = s.readline()
        if not raw:
            continue
        ts = time.strftime("%H:%M:%S")
        txt = raw.decode("ascii", "replace").strip()
        if not txt:
            continue
        f.write(f"{ts} {txt}\n")
        if "PA15=" in txt:
            v = txt.split("PA15=")[1].split()[0]
            if v != prev:
                f.write(f"*** PA15 -> {v} @ {ts}\n")
                prev = v
    f.write(f"===== monitor end {time.strftime('%H:%M:%S')} =====\n")
s.close()
