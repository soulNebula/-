# ARM GNU Toolchain 交叉编译配置（arm-none-eabi-gcc，MSYS2 ucrt64 里的 16.2.0）
# 全部用绝对路径，避免依赖 PATH 顺序（VSCode 任务 / bash / PowerShell 里都能直接跑）
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(TOOLCHAIN_BIN "C:/msys64/ucrt64/bin")

set(CMAKE_C_COMPILER   "${TOOLCHAIN_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_ASM_COMPILER "${TOOLCHAIN_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_AR           "${TOOLCHAIN_BIN}/arm-none-eabi-ar.exe")
set(CMAKE_RANLIB       "${TOOLCHAIN_BIN}/arm-none-eabi-ranlib.exe")
set(CMAKE_OBJCOPY      "${TOOLCHAIN_BIN}/arm-none-eabi-objcopy.exe")
set(CMAKE_OBJDUMP      "${TOOLCHAIN_BIN}/arm-none-eabi-objdump.exe")
set(CMAKE_SIZE         "${TOOLCHAIN_BIN}/arm-none-eabi-size.exe")

# 没有操作系统，链接测试用静态库，避免编译器探测阶段链接失败
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_C_FLAGS_INIT   "-mcpu=cortex-m3 -mthumb -mfloat-abi=soft")
set(CMAKE_ASM_FLAGS_INIT "-mcpu=cortex-m3 -mthumb -mfloat-abi=soft")
# 裸机环境没有 _exit/_sbrk 等系统调用，链接时用 nosys 桩函数
set(CMAKE_EXE_LINKER_FLAGS_INIT "--specs=nosys.specs")
