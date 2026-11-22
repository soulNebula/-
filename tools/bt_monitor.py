#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""蓝牙遥测解析：读 STM32 从 HC-05 / JDY-31 发出来的数据并翻译成人话。

用法：
    python tools/bt_monitor.py -p COM6              # 默认 115200 8N1
    python tools/bt_monitor.py -p COM6 -b 9600
    python tools/bt_monitor.py -p COM6 --raw        # 只打印原始行

协议见 docs/蓝牙数据协议.md。
"""

from __future__ import annotations

import argparse
import sys
import time

try:
    import serial
except ImportError:  # pragma: no cover
    print("[X] 需要 pyserial：pip install pyserial")
    raise SystemExit(2)

MODE = {"I": "待机", "A": "自动避障", "M": "手动", "S": "停车"}
CMD = {
    "F": "前进", "B": "后退", "L": "左转", "R": "右转",
    "X": "原地左旋", "Y": "原地右旋", "S": "刹车", "-": "无",
}
DIR = {"L": "左", "R": "右", "-": ""}


def fmt_frame(parts: list[str]) -> str:
    """T,时间戳,mode,cmd,spd,dist,oL,oR,ang,dir"""
    ts, mode, cmd, spd, dist, ol, orr, ang, d = parts[1:10]
    return (
        f"[{ts}] {MODE.get(mode, mode):4} "
        f"指令 {CMD.get(cmd, cmd):6} 速度 {spd:>3} "
        f"距离 {float(dist):6.1f} cm  左右避障 {ol}/{orr}  "
        f"角度 {ang:>3}°{DIR.get(d, '')}"
    )


def fmt_event(parts: list[str]) -> str:
    """E,时间戳,OBST,L / CLEAR,R / TURN,dir,deg"""
    ts = parts[1]
    what = parts[2]
    t = f"[{ts}] "

    if what == "OBST":
        return t + ("左避障触发 ⚠" if parts[3] == "L" else "右避障触发 ⚠")
    if what == "CLEAR":
        return t + ("左避障解除" if parts[3] == "L" else "右避障解除")
    if what == "TURN":
        return t + f"转弯结束：向{DIR.get(parts[3], parts[3])}转了 {parts[4]}°"
    return t + ",".join(parts[2:])


def main() -> int:
    ap = argparse.ArgumentParser(description="蓝牙遥测解析")
    ap.add_argument("-p", "--port", default="COM6", help="串口（蓝牙配对后 Windows 多出来的那个 COM 口）")
    ap.add_argument("-b", "--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--raw", action="store_true", help="只打印原始行")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.5)
    except Exception as e:  # noqa: BLE001
        print(f"[X] 打不开 {args.port}：{e}")
        print("    先在系统设置里和蓝牙模块配对，确认设备管理器里出现的 COM 口；")
        print("    串口助手/其它程序别占着这个口。")
        return 1

    print(f"[OK] 已连接 {args.port} @ {args.baud} 8N1，Ctrl+C 退出")
    print("     协议见 docs/蓝牙数据协议.md\n")

    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue

            if args.raw or line.startswith("#"):
                print(line)
                continue

            parts = line.split(",")
            try:
                if parts[0] == "T" and len(parts) >= 10:
                    print(fmt_frame(parts))
                elif parts[0] == "E" and len(parts) >= 3:
                    print(fmt_event(parts))
                else:
                    print("?", line)      # READY / OK / PONG 等
            except (ValueError, IndexError):
                print("?", line)
    except KeyboardInterrupt:
        print("\n[OK] 已退出")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
