# 机器人红外避障 + 蓝牙遥测/遥控（STM32F103C8）

> 硬件：STM32F103C8（64 KB Flash / 20 KB RAM）+ L298N + 双直流电机 +
> 左右红外避障探头 + HC-SR04 超声波 + HC-05 / JDY-31 蓝牙模块。
> 开发环境：VSCode + arm-none-eabi-gcc + CMake + Ninja（**唯一构建方式，不依赖 Keil**）。

## 一、现在的功能

| 功能 | 入口 | 说明 |
| --- | --- | --- |
| 启动 / 停车 / 再启动 | 按键 PA15 | 上电待机（电机不动），按一次开始跑；运行中再按 = 停车并回到待机；再按继续 |
| 红外避障 | `Robot_Avoidance()` | 无障碍直行；任一侧探到障碍 → 刹车 200 ms → 后退 1 s → 原地右转（步进 30 ms，最多 7.2 s） |
| 超声波测距 + 速度分级 | `ultrasonic()` / `Update_Speed_Scale()` | 运行中每 80 ms 调度一次；驱动**单次触发**，相邻 TRIG 间隔 ≥65 ms，丢回波按周期最多重试 5 次。待机也每 200 ms 静默刷新距离。**> 30 cm 全速 / 15~30 cm 降速 50% / < 15 cm 急停**，运行时从 USART1 打印 |
| 蓝牙遥测 | `lib/telemetry/telemetry.c` | 每 200 ms 通过 USART3（**9600**）上报一帧 **JSON**，带时间戳：模式 / 指令 / 速度 / 距离 / 左右避障 / 转弯角度 / **车灯状态 / 光敏 ADC**，格式见 [docs/蓝牙数据协议.md](docs/蓝牙数据协议.md) |
| 蓝牙遥控命令 | `lib/btlink/btlink.c` | 手机发 `F/B/L/R/X/Y/S` 才进入手动，`V0~V100` 按百分比调速不接管；手动速度经 `speed_store` 掉电保存到 Flash 最后一页并在周期帧 `vset` 回传，重启恢复，但不改变循迹/避障固定速度；待机可按 PA15 或 APP `G`（自动）/`G1`（手动待命）软件启动；运行中 `H` 等效再按 PA15 停止程序回待机；`O1/O0` 手机开/关车灯；`K1/K0` 进入/退出循迹探头调试（暂停普通 JSON，每 50 ms 输出 `L:n,R:n`）。手动中 2 s 无新动作自动刹停并保持 M，不会自行回自动；`A` 才明确交回自动并恢复光敏灯光 |
| 语音控制 | `lib/voice/voice.c` | SU-03T 经 USART2（9600）：前进/后退/左右/原地转/停止/加减速/**开关车灯**/自动-手动；**加减速立即生效**。查询电量与距离改为**串口输出**（不走喇叭）。协议见 [docs/语音模块协议.md](docs/语音模块协议.md)，烧录见 [docs/语音模块烧录操作清单.md](docs/语音模块烧录操作清单.md) |
| 车灯 / 自动灯光 | `lib/light/`、`lib/sensor/lightsensor.c` | 车灯 **PC13 = 右灯、PB1 = 左灯**（高电平亮，各串 220 Ω）；光敏 AO 接 PA4，**待机和自动模式下都**按环境明暗开关灯，语音手动开关灯会临时接管 |
| 蜂鸣器 | `lib/beep/` | **PB0**（高电平响），上电默认关；遇障短鸣 40 ms 提示（替代语音播报，`BEEP_ON_OBSTACLE` 可关） |
| 电量检测 | `lib/power/` | PA5 分压，**默认关闭**（等 10k+2k 电阻，接好后改 `BATTERY_ENABLE 1`） |
| 红外循迹 | `lib/sensor/Irtracking.c` + `Robot_LineTrack()` | **暂时停用**（`TRACK_ENABLE 0`：循迹模块焊接时 VCC/GND 短路，修复前不接）。修好后改回 1 即恢复 |

主循环、可调参数（速度 / 后退时间 / 旋转步数）都在 [src/main.c](src/main.c)。

## 二、目录结构（总览）

```
7.机器人红外循迹+避障/
├── CMakeLists.txt              # 构建入口（CMake 约定放在源码根）
├── CMakePresets.json           # gcc 预设：Ninja + 输出 build/
├── README.md                   # 本文件
├── CarRemote-App/              # 独立 Android 遥控 APP 工程（Java + Gradle wrapper，可单独构建，见其 README.md）
├── docs/                       # 全部说明文档
│   ├── 接线总表.md             # ★ 一页看完所有模块怎么接
│   ├── 运行说明.md
│   ├── 烧录说明.md
│   ├── ESP8266协议方案.md     # 已归档（模块已撤掉）
│   ├── 蓝牙数据协议.md
│   ├── 语音模块协议.md
│   ├── 语音模块烧录操作清单.md  # 平台配置 + 烧录步骤
│   └── 需求完成度.md            # ★ 甲方需求逐条对照（含遗留问题）
├── env/                        # 【环境文件】只影响“怎么编译”
│   ├── toolchain/arm-none-eabi.cmake      # 交叉编译器/工具链
│   ├── startup/startup_stm32f10x_md.S     # GCC 版启动文件
│   └── linker/STM32F103C8Tx_FLASH.ld      # 链接脚本（64K Flash / 20K RAM）
├── src/                        # 【主入口】
│   ├── main.c                  # 主循环 + 避障逻辑
│   ├── stm32f10x_it.c/.h       # 中断向量实现
│   └── stm32f10x_conf.h        # 标准库裁剪配置
├── lib/                        # 【驱动】一个功能一个文件夹（.h 与 .c 同名成对）
│   ├── core/                   # Delay / timer(TIM3) / sys(位带宏)
│   ├── motor/                  # PWM(TIM4) / robot(运动原语)
│   ├── sensor/                 # Irobstacle / Irtracking / ultrasonic
│   ├── input/                  # Key（PA15）
│   ├── comm/                   # usart(USART1+printf) / Serial / usart3(蓝牙·ESP 共用)
│   ├── btlink/                 # 蓝牙下行命令解析（F/B/L/R/X/Y/S/V）+ 手动模式
│   ├── telemetry/              # 蓝牙遥测：距离/速度/指令/避障/转弯角度
│   ├── display/                # LEDSEG / OLED（本工程未编译 OLED）
│   └── remote/                 # Incontrol（红外遥控接收，未启用）
├── vendor/                     # 【厂商代码】只读，不修改
│   ├── cmsis/                  # 内核 core_cm3 + 器件头 stm32f10x.h + system_*
│   └── stdperiph/              # STM32F10x 标准外设库 3.5（23 组 .c/.h）
├── tools/                      # 【脚本】构建 / 烧录 / 诊断
│   ├── build.py                # CMake 编译封装
│   ├── flash.py                # 串口 ISP 烧录（CH340 / COM30）
│   ├── flash_stlink.py         # ST-Link 烧录 / 连接测试
│   ├── diag/                   # 裸机自检固件 + 串口诊断脚本
│   └── legacy/                 # 早期实验脚本（已失效，仅对照）
└── build/                      # 编译产物（自动生成，不进版本库）
```

## 三、项目结构说明

### 3.1 每个目录放什么、为什么这么分

| 目录 | 放什么 | 规则 |
| --- | --- | --- |
| `src/` | 主入口与应用逻辑 | **只做流程控制**（状态机、按键、何时调避障），不直接操作寄存器 |
| `lib/<功能>/` | 驱动源码 + 头文件 | **一个功能一个文件夹**，`.c`/`.h` 同名成对；头文件也在 `lib/` 下，方便统一 include |
| `lib/btlink/` | 蓝牙下行命令 | 动作/停车命令才进入并续期手动；2 s 没有新动作 → 自动刹停并保持手动接管，`A` 才交回自动 |
| `lib/telemetry/` | 蓝牙遥测上报 | 只读传感器/指令状态，拼 JSON 行，**不控制电机** |
| `vendor/` | ST 原厂代码 | **只读**：CMSIS 内核/器件层 + 标准外设库，升级芯片或库时才动 |
| `env/` | 构建环境 | 工具链、启动文件、链接脚本；换编译器/换芯片只在 `env/` + `vendor/` 里改，不影响业务代码 |
| `docs/` | 说明文档 | 运行、烧录、蓝牙协议（8266 方案已归档），都在这里，不散落根目录 |
| `tools/` | 脚本 | 编译、烧录、诊断；`legacy/` 放历史实验脚本 |
| `build/` | 编译产物 | `Project.elf / .hex / .bin`，随时可删可重建，已在 `.gitignore` |

### 3.2 依赖方向（只能单向调用）

```
src/main.c                 应用逻辑：按键状态机、什么时候跑避障
   │  调用
   ▼
lib/<功能>/ 驱动             初始化 + 对外 API（避障、电机、串口、蓝牙命令、遥测）
   │  读写寄存器
   ▼
vendor/  CMSIS + 标准库     芯片与外设寄存器定义

env/  工具链 / 启动文件 / 链接脚本   ← 只参与“编译链接”，不参与运行
```

约束（保持这套结构不腐化的三条）：

1. **下层不认识上层**：`lib/` 里的驱动不许 `#include "main.h"`、不许写业务逻辑；
2. **驱动之间尽量少依赖**：目前只有 `btlink.c → robot.h`（执行运动命令）和 `telemetry`（只读状态），其余互相独立；
3. **厂商代码零改动**：需要改 `vendor/` 说明设计错了，应该加一层 `lib/` 包装。

### 3.3 新增一个驱动要改哪 3 处

以新增“舵机”为例：

1. 建目录：`lib/servo/servo.c`、`lib/servo/servo.h`；
2. 改 [CMakeLists.txt](CMakeLists.txt) 两处：`DRIVER_SOURCES` 加 `lib/servo/servo.c`，
   `target_include_directories` 加 `lib/servo`；
3. 在 `src/main.c` 里 `#include "servo.h"` 并初始化调用。

> 只加 `#include` 不加 CMake 会报“找不到头文件”，只加源文件不加 include 路径会报“未定义引用”，
> 所以这两处必须同时改。

### 3.4 命名约定

- 驱动文件名 = 模块名（`ultrasonic.c` / `ultrasonic.h`），函数前缀一致（`Ultrasonic_Init`、`UltrasonicGetLength`）；
- 功能文件夹用小写英文单数：`motor` / `sensor` / `input` / `comm` / `display` / `remote`；
- 蓝牙相关：下行命令在 `lib/btlink/`、上行数据在 `lib/telemetry/`、串口底层在 `lib/comm/usart3.c`，各管一段别混放。

## 四、快速开始

```bash
# 编译（产物 build/Project.elf / .hex / .bin）
python tools/build.py
# 或：cmake --preset gcc && cmake --build --preset gcc
```

VSCode 里 **Ctrl + Shift + B** = 编译 + ST-Link 烧录；**F5** = ST-Link 调试。
没插 ST-Link 时用任务「编译并烧录 (GCC + COM30)」走串口 ISP。

细节见 [docs/烧录说明.md](docs/烧录说明.md)，跑车步骤见 [docs/运行说明.md](docs/运行说明.md)。

## 五、资源占用（GCC 构建，实测）

```
FLASH: 38296 B / 64 KB (58.44%)
RAM  : 4184 B  / 20 KB (20.43%)
```

## 六、源码编码约定（重要）

不同环境下编码不同，改动前先看清 VS Code 右下角：

| 环境 | 用途 | 编码 |
| --- | --- | --- |
| VS Code（当前开发环境） | 编写、阅读 | **UTF-8（无 BOM）** |
| 交付环境（若对方用 Keil 打开） | 交付、备份 | **GBK（ANSI）** |

当前状态：

- `src/`、`lib/core/timer.*`、`lib/comm/usart.*`、`lib/telemetry/`、`lib/btlink/`：UTF-8；
- `lib/motor/`、`lib/sensor/`、`lib/display/`、`lib/remote/` 等原有文件：GBK（未改动）。

交付前转码（在项目根目录的 Git Bash 里逐个文件做）：

```bash
iconv -f UTF-8 -t GBK src/main.c > src/main_gbk.tmp && mv src/main_gbk.tmp src/main.c
```

**⚠️ GBK 文件不要在 VS Code 把它当成 UTF-8 的情况下直接保存**，否则中文注释会变成 `�` 永久损坏（本工程已发生过一次）。
打开旧文件前先确认右下角编码；乱码时用 `Reopen with Encoding → GBK` 重开。

## 七、已知限制

- 蓝牙上报的“转弯角度”是按时间×角速度**估算**的（本车无陀螺仪/编码器），系数在 `lib/telemetry/telemetry.h` 里标定；
- USART3（PB10/PB11）专供蓝牙，波特率 **9600** 在 `lib/comm/usart3.h`（匹配 JDY-31 出厂默认）；
- 电机采用**软启动**（起步 64 ms 爬坡），降低 6 节电池供电时的启动冲击电流；
- 超声波每次只触发一次（有效回波通常几毫秒；无回波时上升沿最多等约 35 ms，并按 ≥65 ms 周期最多重试 5 次），重试期间主循环阻塞；
- 避障的长动作（后退 1 s、旋转最长 7.2 s）是阻塞的，期间网络命令会被丢弃；
- PA15 默认是 JTDI，代码未显式关闭 JTAG（目前靠 JTDI 本身是上拉输入才能读到按键）。

## 八、文档索引

- [docs/接线总表.md](docs/接线总表.md)：**电源、全部引脚、每个模块怎么接、自查清单**（忘了先看这个）
- [docs/运行说明.md](docs/运行说明.md)：上电到跑起来、行为表、引脚表、常见问题
- [docs/烧录说明.md](docs/烧录说明.md)：编译环境、ST-Link / 串口 ISP、VSCode 任务、排错
- [docs/蓝牙数据协议.md](docs/蓝牙数据协议.md)：蓝牙接线、数据帧字段、角度标定、手机端查看方法
- [docs/语音模块协议.md](docs/语音模块协议.md)：SU-03T 接线、平台命令词配置、播报词条、扩展方法
- [docs/语音模块烧录操作清单.md](docs/语音模块烧录操作清单.md)：智能公元平台配置 + USB-TTL 烧录全流程
- [docs/需求完成度.md](docs/需求完成度.md)：**甲方 6 项需求逐条对照、遗留问题、现场验收步骤**
- [docs/ESP8266协议方案.md](docs/ESP8266协议方案.md)：**已归档**（8266 模块已撤掉，仅作历史参考）
