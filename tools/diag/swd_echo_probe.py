#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""经 ST-Link SWD 在板子待机时运行纯 SRAM 探测例程，直接观测 PA0(TRIG)/PA1(ECHO)。

不写 Flash、不调用固件函数、不启动电机。例程执行完回到 BKPT，主机读取结果后还原寄存器与临时 RAM。
默认使用内嵌的探测二进制（由 swd_echo_probe.c 按下方编译参数生成）；
用法：python tools/diag/swd_echo_probe.py [--bin 自行编译的二进制]

重新编译（在 tools/diag 目录、MSYS2 ucrt64 工具链）：
  arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -ffreestanding -fno-builtin -fno-common \
    -nostdlib -nodefaultlibs -nostartfiles -Wl,-Ttext=0x20002000 -Wl,--build-id=none \
    -Wl,-e,probe_entry -o echo_probe.elf swd_echo_probe.c
  arm-none-eabi-objcopy -O binary echo_probe.elf echo_probe.bin
"""
from __future__ import annotations

import argparse
import base64
import struct
import sys
import time
from pathlib import Path

from pyocd.core.helpers import ConnectHelper
from pyocd.core.target import Target

HERE = Path(__file__).resolve().parent
SN = "56FF73066789555658331767"
CODE = 0x20002000
RESULT = 0x20002400
SCRATCH = 0x20003F18
BKPT = 0xBE00
MAGIC = 0x5A10A5C0
TRIALS = 10
STRIDE = 8
BASE = 64
REGS = ["r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
        "sp", "lr", "pc", "xpsr", "primask", "basepri", "faultmask", "control"]
DEFAULT_STUB_B64 = (
    "ACAt6fBPfkt+SoewQ/gEC5NC+9F8SgAk0vgAOE/wAQkBk9L4DDikRgKTT/CAQ9P4KBQmRgOR0/gsFKNGBJHS+AAYpkYh8P8BQfCDAcL4ABjS+AwYoEYh8AIBwvgMGE/0gDHC+BAYRyHD+AAEw/goFE/2/3HD+CwUw/gUlMP4JATD+ACU0/gkFGBI0vgIGHUcAWAR8AIBHL8uRgEh0/gkpML4EJjT+CRUpesKBa2yEy342dP4JFTS+Ah4BZXS+AxYR2CFYAWdB/ABB6XrCgWtssVgT/SANcL4EFjS+AhYu0TFYdP4JHTS+AhYrQcH1EfyL1rT+CRU7RutslVF89nS+Aio0/gkVBrwAg+l6wcFrbIFYW/Q0/gkdAjxAQjS+AhYrQcH1U72XyrT+CRU7RutslVF89nT+CRU7RutskVh0vgIWK0HWb9B8AwBDvEBDkHwJAEBNIFh0/gkVE72XyfT+CQUSRuJsrlC99kpSSAwiEKL0U/wICInScL4ABQKIcL4BBQhScL4CITC+AzkwvgQtML4FMTC+BhEwvgcZNH4AAjC+CAE0fgMCML4JATR+AgYwvgoFNP4ABTC+CwU0/goFML4MBTT+CwUwvg0FNP4JDSbssL4ODQBm8L4PDQCm8L4QDQDm8L4RDQEm8L4SDQHsL3o8I9B8BABDPEBDKrnAL8AJAAgACgAIAAAAUAAJQAgQCYAIMClEFo="
)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", dest="bin_path", default=None)
    ap.add_argument("--timeout", type=float, default=3.5)
    args = ap.parse_args()
    code = Path(args.bin_path).read_bytes() if args.bin_path else base64.b64decode(DEFAULT_STUB_B64)
    print("probe stub: %d bytes @ 0x%08X" % (len(code), CODE))

    sess = ConnectHelper.session_with_chosen_probe(
        unique_id=SN, target_override="stm32f103c8", frequency=4000000,
        blocking=True, options={"connect_mode": "halt", "resume_on_disconnect": True})
    if sess is None:
        print("找不到 ST-Link")
        return 2
    rc = 0
    with sess:
        t = sess.target
        core = t.selected_core if getattr(t, "selected_core", None) else list(t.cores.values())[0]
        saved = {r: core.read_core_register(r) for r in REGS}
        print("saved pc=%08X sp=%08X lr=%08X xpsr=%08X" %
              (saved["pc"], saved["sp"], saved["lr"], saved["xpsr"]))
        code_old = bytes(core.read_memory_block8(CODE, len(code)))
        res_old = bytes(core.read_memory_block8(RESULT, 1024))
        scratch_old = core.read16(SCRATCH)
        try:
            t.write_memory_block8(CODE, code)
            assert bytes(core.read_memory_block8(CODE, len(code))) == code
            core.write16(SCRATCH, BKPT)
            core.write_core_register("pc", CODE | 1)
            core.write_core_register("lr", SCRATCH | 1)
            t0 = time.perf_counter()
            t.resume()
            halt_pc = None
            while time.perf_counter() - t0 < args.timeout:
                if core.get_state() == Target.State.HALTED:
                    halt_pc = core.read_core_register("pc") & 0xFFFFFFFF
                    break
                time.sleep(0.001)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            if halt_pc is None:
                core.halt()
                print("TIMEOUT pc=%08X" % core.read_core_register("pc"))
                rc = 4
            elif halt_pc != SCRATCH:
                core.halt()
                print("停在了意外地址 pc=%08X" % halt_pc)
                rc = 5
            else:
                raw = bytes(core.read_memory_block8(RESULT, 1024))
                w = struct.unpack("<256I", raw)
                print("stub 运行 %.1f ms，返回 scratch=%08X" % (dt_ms, halt_pc))
                if w[0] != MAGIC:
                    print("魔数不对：%08X" % w[0])
                    rc = 6
                else:
                    n = w[1]
                    print("尝试次数=%u  TRIG 高电平回读成功=%u  ECHO 上升沿=%u  下降沿=%u" % (n, w[4], w[2], w[3]))
                    print("ECHO 上升沿超时=%u  下降沿超时=%u  触发前 ECHO 已高=%u" % (w[5], w[6], w[7]))
                    print("结束寄存器: GPIOA_CRL=%08X ODR=%08X IDR=%08X TIM3_CR1=%08X PSC=%u ARR=%u" %
                          (w[8], w[9], w[10], w[11], w[12] & 0xFFFF, w[13] & 0xFFFF))
                    print("原寄存器:   GPIOA_CRL=%08X ODR=%08X PSC=%u ARR=%u" % (w[15], w[16], w[17] & 0xFFFF, w[18] & 0xFFFF))
                    print(" #  trig前IDR  高时IDR/ODR  触发脉宽us  TRIG后IDR  上升等待us  ECHO高宽us  flags")
                    for i in range(n):
                        b = BASE + i * STRIDE
                        fl = w[b + 6]
                        desc = []
                        if fl & 1: desc.append("预高")
                        if fl & 4: desc.append("上升")
                        if fl & 8: desc.append("下降")
                        if fl & 16: desc.append("上升超时")
                        if fl & 32: desc.append("下降超时")
                        print(" %2u  %08X   %08X/%08X  %10u  %08X  %10u  %10u  %02X(%s)" % (
                            i + 1, w[b], w[b + 1], w[b + 2], w[b + 3], w[b + 7], w[b + 4], w[b + 5], fl, ",".join(desc)))
        finally:
            if core.get_state() != Target.State.HALTED:
                core.halt()
            try:
                core.write16(SCRATCH, scratch_old)
                t.write_memory_block8(CODE, code_old)
                t.write_memory_block8(RESULT, res_old)
                for r in REGS:
                    if r == "control":
                        continue
                    core.write_core_register(r, saved[r])
                core.write_core_register("control", saved["control"])
            except Exception as e:  # noqa: BLE001
                print("恢复异常:", e)
                rc = 7
            t.resume()
            time.sleep(0.05)
            print("恢复后状态:", core.get_state())
    return rc


if __name__ == "__main__":
    sys.exit(main())
