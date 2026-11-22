#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 ST-Link（SWD）烧录 / 连接测试。

底层直接用 STM32CubeProgrammer CLI —— 就是 VSCode 里 STM32Cube 扩展自带的那个 bundle，
不需要另外装软件。

用法：
    python tools/flash_stlink.py                  # 烧 build/Project.hex
    python tools/flash_stlink.py -f build/Project.hex
    python tools/flash_stlink.py --info           # 只连接、读芯片信息
    python tools/flash_stlink.py --erase          # 全片擦除

接线（4 根线）：
    ST-Link 3.3V  -> 板子 3.3V    （板子自己有电可不接）
    ST-Link GND   -> 板子 GND     （必须共地）
    ST-Link SWDIO -> PA13
    ST-Link SWCLK -> PA14
"""

from __future__ import annotations

import argparse
import glob
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_HEX = ROOT / "build" / "Project.hex"

HOME = Path(os.path.expanduser("~"))


def find_cube_cli() -> list[str] | None:
    """优先用 STM32Cube 扩展自带的 cube.exe（会自动带上 programmer 的 PATH）。"""
    pattern = str(HOME / ".vscode" / "extensions" /
                  "stmicroelectronics.stm32cube-ide-core-*" /
                  "resources" / "binaries" / "win32" / "x86_64" / "cube.exe")
    matches = sorted(glob.glob(pattern))
    if matches:
        return [matches[-1], "programmer"]

    # 退路：直接找 STM32CubeProgrammer 的 bundle
    pattern = str(HOME / "AppData" / "Local" / "stm32cube" / "bundles" /
                  "programmer" / "*" / "bin" / "STM32_Programmer_CLI.exe")
    matches = sorted(glob.glob(pattern))
    if matches:
        return [matches[-1]]
    return None


def run(cmd: list[str], timeout: int = 120) -> tuple[int, str]:
    print("> " + " ".join(Path(c).name if i == 0 else c for i, c in enumerate(cmd)))
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, errors="replace",
                              timeout=timeout)
        return proc.returncode, (proc.stdout or "") + (proc.stderr or "")
    except subprocess.TimeoutExpired:
        return 124, "读取 ST-Link 超时"


def main() -> int:
    parser = argparse.ArgumentParser(description="ST-Link(SWD) 烧录 STM32F103C8")
    parser.add_argument("-f", "--file", default=str(DEFAULT_HEX), help="hex/elf/bin 文件")
    parser.add_argument("--info", action="store_true", help="只连接看芯片信息")
    parser.add_argument("--erase", action="store_true", help="全片擦除")
    parser.add_argument("--freq", default="4000", help="SWD 频率 kHz，默认 4000")
    args = parser.parse_args()

    cli = find_cube_cli()
    if not cli:
        print("[X] 找不到 STM32CubeProgrammer（python tools/flash_stlink.py 需要 STM32Cube 扩展）")
        return 2

    connect = ["-c", f"port=SWD freq={args.freq}"]

    if args.info:
        print("[1/1] 连接 ST-Link（读芯片信息）...")
        rc, out = run(cli + connect)
        ok = "Device name" in out or "Device ID" in out
        print(out.strip()[-1500:])
        if ok:
            print("\n[OK] ST-Link 连接正常")
            return 0
        print("\n[X] 没连上 ST-Link：检查 USB 线、SWD 四根线（GND/SWDIO/SWCLK）、板子是否上电")
        return 1

    if args.erase:
        print("[1/1] 全片擦除 ...")
        rc, out = run(cli + connect + ["-e", "all"])
        print(out.strip()[-800:])
        ok = "Erasing" in out or "erase" in out.lower() and "Error" not in out
        print("\n擦除完成。" if ok else "\n擦除失败。")
        return 0 if ok else 1

    hex_path = Path(args.file)
    if not hex_path.is_file():
        print(f"[X] 找不到固件：{hex_path}")
        print("    先按 Ctrl+Shift+B 编译一次。")
        return 2

    print(f"[1/2] 固件：{hex_path}（{hex_path.stat().st_size} 字节）")
    print("[2/2] ST-Link 连接 + 擦除 + 写入 + 校验 + 复位运行 ...")
    # -w 写入, -v 校验, -rst 烧完复位运行
    rc, out = run(cli + connect + ["-w", str(hex_path), "-v", "-rst"])
    print(out.strip()[-2000:])

    ok = ("Download verified successfully" in out
          or "File download complete" in out) and "Error" not in out
    if ok:
        print("\n[OK] 烧录成功，程序已复位运行 ✔")
        print("     以后改代码：Ctrl+Shift+B（编译并烧录）即可。")
        return 0
    print("\n[X] 烧录失败。常见原因：")
    print("    1. ST-Link 没插好 / 没共地 / SWDIO、SWCLK 接反（SWDIO=PA13，SWCLK=PA14）")
    print("    2. 板子没供电，或 ST-Link 的 3.3V 带不动")
    print("    3. 芯片被读保护（试试 python tools/flash_stlink.py --erase）")
    print("    4. 换个 USB 口 / 换根线")
    return 1


if __name__ == "__main__":
    sys.exit(main())
