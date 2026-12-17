#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 CMake + arm-none-eabi-gcc 编译本工程（VSCode 任务“编译 (GCC/CMake)”调用）。

产物：
    build/Project.elf
    build/Project.hex   ← 烧录用这个
    build/Project.bin
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# 本机已装的工具（MSYS2 ucrt64：ARM GCC 16.2 + CMake 4.4 + Ninja）
TOOLCHAIN_BIN = Path(r"C:\msys64\ucrt64\bin")
CMAKE = Path(r"C:\msys64\ucrt64\bin\cmake.exe")
NINJA = Path(r"C:\msys64\ucrt64\bin\ninja.exe")


def build_env() -> dict:
    # 编译器在 env/toolchain/arm-none-eabi.cmake 里已经写成绝对路径，
    # 这里只补 CMake/Ninja 的路径，不改动调用方（VSCode / bash）的 PATH 顺序。
    env = os.environ.copy()
    parts = [str(TOOLCHAIN_BIN), str(CMAKE.parent), str(NINJA.parent), env.get("PATH", "")]
    env["PATH"] = os.pathsep.join(p for p in parts if p)
    env["PYTHONUTF8"] = "1"
    return env


def run(cmd: list[str], env: dict) -> int:
    print("> " + " ".join(cmd))
    return subprocess.call(cmd, cwd=ROOT, env=env)


def main() -> int:
    for tool, path in (("cmake", CMAKE), ("ninja", NINJA), ("arm-none-eabi-gcc", TOOLCHAIN_BIN / "arm-none-eabi-gcc.exe")):
        if not path.exists():
            print(f"[X] 找不到 {tool}：{path}")
            return 2

    env = build_env()

    print("[1/2] CMake 配置 ...")
    rc = run([str(CMAKE), "--preset", "gcc"], env)
    if rc != 0:
        print("[X] 配置失败")
        return rc

    print("[2/2] 编译 ...")
    rc = run([str(CMAKE), "--build", "--preset", "gcc"], env)
    if rc != 0:
        print("[X] 编译失败，看上面的报错")
        return rc

    build_dir = ROOT / "build"
    outputs = [build_dir / n for n in ("Project.elf", "Project.hex", "Project.bin")]
    missing = [p.name for p in outputs if not p.exists()]
    if missing:
        print("[X] 编译完成但缺少产物：" + ", ".join(missing))
        return 3

    print("\n[OK] 编译成功：")
    for p in outputs:
        print(f"     {p.relative_to(ROOT)}  ({p.stat().st_size} 字节)")

    # gdb 在中文路径下 load（下载）会报 Invalid argument，
    # 所以额外复制一份 elf 到纯英文路径，给 VSCode 的 ST-Link 调试用。
    ascii_dir = Path(r"C:\Users\Administrator\zy10a_build")
    ascii_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(build_dir / "Project.elf", ascii_dir / "Project.elf")
    # STM32CubeProgrammer CLI 不接受中文路径，烧录用 hex 也拷一份到英文路径
    shutil.copy2(build_dir / "Project.hex", ascii_dir / "Project.hex")
    print(f"     {ascii_dir / 'Project.elf'}  （调试用副本，英文路径）")
    print(f"     {ascii_dir / 'Project.hex'}  （ST-Link 烧录用，英文路径）")

    print("\n下一步：Ctrl+Shift+B 就是编译并烧录；调试按 F5。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
