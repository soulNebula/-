# 历史实验脚本（已失效，仅作对照）

这里的 `build/` 是早期“不用 CMake、直接调 arm-none-eabi-gcc”的实验：

| 文件 | 用途 |
| --- | --- |
| `build.sh` | 手工编译 + 链接的批处理脚本 |
| `rewrite_main.py` | 改写 `main.c` 生成可编译副本的临时脚本 |
| `link.ld` / `libc_stub.c` | 当时用的链接脚本和 newlib 桩 |
| `elf2bin.py` | ELF → BIN 转换 |
| `main_orig.c.bak` | 改写前的 `main.c` 备份 |

这些脚本里的路径写死在重构前的 `User/main.c`、`Hardware/…`，**现在已经跑不通**，
保留只为对照历史思路。

正常编译请用仓库根的 [build.py](../build.py)（`cmake --preset gcc` + `cmake --build --preset gcc`）。
