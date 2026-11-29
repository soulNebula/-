#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""蓝牙遥测解析：读 STM32 从 HC-05 / JDY-31 发出来的数据并翻译成人话。

用法：
    python tools/bt_monitor.py -p COM6              # 默认 9600 8N1
    python tools/bt_monitor.py -p COM6 -b 9600
    python tools/bt_monitor.py -p COM6 --raw        # 只打印原始行

协议见 docs/蓝牙数据协议.md。
"""

from __future__ import annotations

import argparse
import json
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


def fmt_frame(d: dict) -> str:
    """周期 JSON 帧：t/mode/cmd/spd/dist/oL/oR/ang/dir/light/adc"""
    light = "亮" if d.get("light", 0) else "灭"
    return (
        f"[{d.get('t','')}] {MODE.get(d.get('mode',''), d.get('mode','')):4} "
        f"指令 {CMD.get(d.get('cmd',''), d.get('cmd','')):6} 速度 {d.get('spd',0):>3} "
        f"距离 {float(d.get('dist',-1)):6.1f} cm  避障 {d.get('oL',0)}/{d.get('oR',0)}  "
        f"角度 {d.get('ang',0):>3}°{DIR.get(d.get('dir',''), '')}  "
        f"车灯 {light}  光敏ADC {d.get('adc',0)}"
    )


def fmt_event(d: dict) -> str:
    """事件 JSON 帧：e=OBST/CLEAR(side) / TURN(dir,deg) / HELLO"""
    tt = f"[{d.get('t','')}] "
    e = d.get("e", "")
    if e == "OBST":
        return tt + ("左避障触发 ⚠" if d.get("side") == "L" else "右避障触发 ⚠")
    if e == "CLEAR":
        return tt + ("左避障解除" if d.get("side") == "L" else "右避障解除")
    if e == "TURN":
        return tt + f"转弯结束：向{DIR.get(d.get('dir',''), d.get('dir',''))}转了 {d.get('deg',0)}°"
    if e == "HELLO":
        return tt + "遥测链路已连接"
    return tt + json.dumps(d, ensure_ascii=False)


def main() -> int:
    ap = argparse.ArgumentParser(description="蓝牙遥测解析")
    ap.add_argument("-p", "--port", default="COM6", help="串口（蓝牙配对后 Windows 多出来的那个 COM 口）")
    ap.add_argument("-b", "--baud", type=int, default=9600, help="波特率，默认 9600")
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

            try:
                d = json.loads(line)
            except json.JSONDecodeError:
                print("?", line)          # OK / ERR / PONG 等非 JSON 回复
                continue

            try:
                if "spd" in d:            # 周期帧
                    print(fmt_frame(d))
                elif "e" in d:            # 事件帧 / HELLO
                    print(fmt_event(d))
                else:
                    print("?", line)
            except (ValueError, KeyError, TypeError):
                print("?", line)
    except KeyboardInterrupt:
        print("\n[OK] 已退出")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
