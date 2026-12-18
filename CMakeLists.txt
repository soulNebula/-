# =============================================================================
# 机器人红外循迹+避障 —— VSCode / arm-none-eabi-gcc / CMake 工程
#
# 目录约定（重构后）：
#   src/              主入口（main.c、中断向量实现、外设配置头）
#   lib/<功能>/       每个功能一个文件夹：驱动源码 + 头文件
#     core/           Delay、timer、sys（位带/底层宏）
#     motor/          PWM(TIM4)、robot（运动原语）
#     sensor/         Irobstacle、Irtracking、ultrasonic、lightsensor（光敏 AO）
#     input/          Key
#     comm/           usart(USART1/printf)、Serial、usart3(蓝牙)、usart2(语音模块)
#     btlink/         蓝牙下行命令解析（F/B/L/R/X/Y/S/V）+ 手动模式
#     telemetry/      蓝牙遥测：距离/速度/指令/避障/转弯角度
#     voice/          SU-03T 语音命令解析 + 播报
#     light/          车灯（PB0）
#     power/          电池电压检测（PA5 分压）
#     state/          整车状态快照 CarState（供避障逻辑读取）
#     display/        LEDSEG、OLED（本工程未编译 OLED）
#     remote/         Incontrol（红外遥控接收，未启用）
#   vendor/           ST 原厂代码（CMSIS 器件层 + 标准外设库），不修改
#   env/              构建环境（工具链、启动文件、链接脚本）
#   docs/             说明文档
#   tools/            编译/烧录/诊断脚本
# =============================================================================
cmake_minimum_required(VERSION 3.21)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
  set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/env/toolchain/arm-none-eabi.cmake" CACHE FILEPATH "")
endif()

project(Project C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ---------- ST 标准外设库（vendor/stdperiph） ----------
set(SPL_SOURCES
  vendor/stdperiph/misc.c
  vendor/stdperiph/stm32f10x_adc.c
  vendor/stdperiph/stm32f10x_bkp.c
  vendor/stdperiph/stm32f10x_can.c
  vendor/stdperiph/stm32f10x_cec.c
  vendor/stdperiph/stm32f10x_crc.c
  vendor/stdperiph/stm32f10x_dac.c
  vendor/stdperiph/stm32f10x_dbgmcu.c
  vendor/stdperiph/stm32f10x_dma.c
  vendor/stdperiph/stm32f10x_exti.c
  vendor/stdperiph/stm32f10x_flash.c
  vendor/stdperiph/stm32f10x_fsmc.c
  vendor/stdperiph/stm32f10x_gpio.c
  vendor/stdperiph/stm32f10x_i2c.c
  vendor/stdperiph/stm32f10x_iwdg.c
  vendor/stdperiph/stm32f10x_pwr.c
  vendor/stdperiph/stm32f10x_rcc.c
  vendor/stdperiph/stm32f10x_rtc.c
  vendor/stdperiph/stm32f10x_sdio.c
  vendor/stdperiph/stm32f10x_spi.c
  vendor/stdperiph/stm32f10x_tim.c
  vendor/stdperiph/stm32f10x_usart.c
  vendor/stdperiph/stm32f10x_wwdg.c
)

# ---------- 主入口（src） ----------
set(SRC_SOURCES
  src/main.c
  src/stm32f10x_it.c
)

# ---------- 驱动（lib/<功能>/） ----------
set(DRIVER_SOURCES
  lib/core/Delay.c
  lib/core/timer.c
  lib/motor/PWM.c
  lib/motor/robot.c
  lib/sensor/Irobstacle.c
  lib/sensor/Irtracking.c
  lib/sensor/linetracker.c
  lib/sensor/ultrasonic.c
  lib/nav/detour.c
  lib/sensor/lightsensor.c
  lib/input/Key.c
  lib/comm/usart.c
  lib/comm/Serial.c
  lib/comm/usart3.c
  lib/comm/usart2.c
  lib/telemetry/telemetry.c
  lib/btlink/btlink.c
  lib/btlink/speed_store.c
  lib/voice/voice.c
  lib/state/carstate.c
  lib/light/light.c
  lib/beep/beep.c
  lib/power/battery.c
  lib/display/LEDSEG.c
  lib/remote/Incontrol.c
)

# ---------- 厂商内核 / 启动文件 ----------
set(CMSIS_SOURCES
  # vendor/cmsis/core_cm3.c 是给 ARMCC 用的汇编桩，GCC 下用 core_cm3.h 的内联实现，不编译
  vendor/cmsis/system_stm32f10x.c
)
set(STARTUP_ASM env/startup/startup_stm32f10x_md.S)
set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/env/linker/STM32F103C8Tx_FLASH.ld)

add_executable(${PROJECT_NAME}
  ${STARTUP_ASM}
  ${SPL_SOURCES}
  ${CMSIS_SOURCES}
  ${DRIVER_SOURCES}
  ${SRC_SOURCES}
)

# 让可执行文件叫 Project.elf（而不是没有后缀的 Project）
set_target_properties(${PROJECT_NAME} PROPERTIES SUFFIX ".elf")

target_include_directories(${PROJECT_NAME} PRIVATE
  src
  vendor/cmsis
  vendor/stdperiph
  lib/core
  lib/motor
  lib/sensor
  lib/input
  lib/comm
  lib/telemetry
  lib/btlink
  lib/voice
  lib/state
  lib/beep
  lib/light
  lib/power
  lib/display
  lib/remote
  lib/nav
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
  USE_STDPERIPH_DRIVER
  STM32F10X_MD
)

target_compile_options(${PROJECT_NAME} PRIVATE
  -Wall
  -fdata-sections
  -ffunction-sections
  -fno-common
)

target_link_options(${PROJECT_NAME} PRIVATE
  -T${LINKER_SCRIPT}
  -Wl,--gc-sections
  -Wl,-Map=${PROJECT_NAME}.map
  -Wl,--print-memory-usage
  # --specs=nosys.specs 已在 env/toolchain/arm-none-eabi.cmake 的全局链接参数里，这里不要重复加
)

# 生成 hex / bin（方便直接用 ST-Link 或串口 ISP 烧录）
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
  COMMENT "生成 Project.hex / Project.bin"
)
