#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 COM30 上读 diag 固件的串口输出（115200 8N1）。
打开端口可能会被 CH340 的 DTR/RTS 自动复位电路影响，这里依次尝试几种电平组合。"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM30"
BAUD = 115200


def read_for(secs=3.0, dtr=None, rts=None, pulse_reset=False):
    s = serial.Serial()
    s.port = PORT
    s.baudrate = BAUD
    s.timeout = 0.2
    s.open()
    try:
        if dtr is not None:
            s.dtr = dtr
        if rts is not None:
            s.rts = rts
        time.sleep(0.2)
        if pulse_reset:
            s.dtr = False
            time.sleep(0.05)
            s.dtr = True
            time.sleep(0.2)
        data = b""
        t0 = time.time()
        while time.time() - t0 < secs:
            chunk = s.read(512)
            if chunk:
                data += chunk
        return data
    finally:
        s.close()


def main():
    combos = [
        ("default", dict(secs=3.0)),
        ("dtr=1 rts=0", dict(secs=3.0, dtr=True, rts=False)),
        ("dtr=1 rts=0 +reset", dict(secs=4.0, dtr=True, rts=False, pulse_reset=True)),
        ("dtr=0 rts=0 +reset", dict(secs=3.0, dtr=False, rts=False, pulse_reset=True)),
        ("dtr=1 rts=1 +reset", dict(secs=3.0, dtr=True, rts=True, pulse_reset=True)),
    ]
    for name, kw in combos:
        try:
            data = read_for(**kw)
        except Exception as e:  # noqa: BLE001
            print(f"[{name}] ERROR {e}")
            continue
        print(f"[{name}] got {len(data)} bytes")
        if data:
            print(repr(data[:600]))
            print("---text---")
            print(data.decode("ascii", "replace")[:600])


if __name__ == "__main__":
    main()
