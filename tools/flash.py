#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通过 CH340 串口 (STM32 内置 UART 下载协议) 把 Project.hex 烧录到 STM32F103C8。

用法（在 VSCode 里见 烧录说明.md）：
    python tools/flash.py                 # 烧录 build/Project.hex（GCC 编译产物）到 COM30
    python tools/flash.py -p COM5         # 换端口
    python tools/flash.py --file xxx.hex  # 烧录别的 hex
    python tools/flash.py --erase-only    # 只整片擦除
    python tools/flash.py --info          # 只看芯片信息（相当于“联通测试”）

原理：STM32F103 出厂自带系统存储区 bootloader (AN3155)，上电时 BOOT0=1 就进
下载模式，通过 USART1 (PA9/PA10) 接收数据。这块板的 CH340 的 DTR/RTS 已经
接到 NRST/BOOT0，所以工具会自动复位并进入下载模式，不用手动拨跳线、按复位。
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_HEX = ROOT / "build" / "Project.hex"


def hex_to_bin(hex_path: Path) -> Path:
    """生成的 hex 以 0x08000000 为起始地址，stm32loader 只接受从 0 起的 bin，
    所以这里用 intelhex 把 hex 转成存放在 Flash 起始处的 bin。"""
    from intelhex import IntelHex

    image = IntelHex(str(hex_path))
    if not image.addresses():
        raise SystemExit(f"[X] hex 是空的：{hex_path}")
    start = min(image.addresses())
    if start != 0x08000000:
        raise SystemExit(f"[X] hex 起始地址是 {start:#010x}，不是 0x08000000，烧录位置不对。")
    end = max(image.addresses()) + 1
    data = image.tobinarray(start=start, size=end - start)
    bin_path = hex_path.with_suffix(".bin")
    bin_path.write_bytes(bytes(data))
    return bin_path


def run_loader(extra: list[str]) -> int:
    cmd = [sys.executable, "-m", "stm32loader", *extra]
    print("> " + " ".join(cmd[1:]))
    return subprocess.call(cmd)


def main() -> int:
    parser = argparse.ArgumentParser(description="烧录 STM32F103C8 (串口 ISP)")
    parser.add_argument("-p", "--port", default="COM30", help="串口，默认 COM30")
    parser.add_argument("-b", "--baud", default="115200", help="波特率，默认 115200")
    parser.add_argument("-f", "--file", default=str(DEFAULT_HEX), help="要烧录的 hex 文件")
    parser.add_argument("--erase-only", action="store_true", help="只整片擦除")
    parser.add_argument("--info", action="store_true", help="只读芯片信息")
    parser.add_argument("--no-run", action="store_true", help="烧完不自动运行")
    args = parser.parse_args()

    # -R / -B：这块板 CH340 的 DTR 直接接 NRST、RTS 直接接 BOOT0（TTL 真电平），
    # 必须让 stm32loader 按“高电平=释放复位 / 高电平=BOOT0=1”来操作。
    base = ["-p", args.port, "-b", args.baud, "-f", "F1", "-R", "-B"]

    if args.info:
        print(f"[1/1] 连接 {args.port} ...")
        return run_loader(base)

    if args.erase_only:
        print(f"[1/1] 擦除 {args.port} 整片 Flash ...")
        rc = run_loader(base + ["-e"])
        print("\n擦除完成。" if rc == 0 else "\n擦除失败，见上面的报错。")
        return rc

    hex_path = Path(args.file)
    if not hex_path.is_file():
        print(f"[X] 找不到固件：{hex_path}")
        print("    先编译一次：python tools/build.py（产物在 build/Project.hex）。")
        return 2
    size = hex_path.stat().st_size
    print(f"[1/3] 固件：{hex_path}（{size} 字节）")

    flash_file = hex_path
    if hex_path.suffix.lower() == ".hex":
        flash_file = hex_to_bin(hex_path)
        print(f"      → 已转成 bin：{flash_file.name}（{flash_file.stat().st_size} 字节）")

    print(f"[2/3] 连接 {args.port}，擦除 + 写入 + 校验 ...")

    cmd = base + ["-e", "-w", "-v", str(flash_file)]
    if not args.no_run:
        cmd += ["-g", "0x08000000"]
    rc = run_loader(cmd)

    if rc == 0:
        print("[3/3] 烧录成功 ✔")
        if not args.no_run:
            print("      程序已从 0x08000000 启动，拔掉串口后小车即可独立运行。")
        print("      以后改了代码：VSCode 里 Ctrl+Shift+B（编译并烧录）一条龙搞定。")
    else:
        print("[3/3] 烧录失败 ✘")
        print("      排查顺序：")
        print("      1. 串口是否被串口助手占用（先关掉）")
        print("      2. 端口号是否还是 COM30（设备管理器 → 端口）")
        print("      3. 板子是否上电，CH340 的 TX/RX/GND 是否接到 PA10/PA9/GND")
        print("      4. 板子被读保护时加参数：python tools/flash.py --erase-only 先试")
    return rc


if __name__ == "__main__":
    sys.exit(main())
