#ifndef __VOICE_H
#define __VOICE_H

#include "stm32f10x.h"

/*
 * SU-03T 语音模块（USART2：PA2=TX / PA3=RX，9600 8N1）
 *
 * 下行（模块 -> STM32）：一行一个命令词（ASCII，见 docs/语音模块协议.md）
 *   FWD / BACK / LEFT / RIGHT / SPIN_L / SPIN_R / STOP
 *   SPD_UP / SPD_DN / LIGHT_ON / LIGHT_OFF / MODE_AUTO / MODE_MANUAL
 *   Q_BAT / Q_DIST
 *
 * 上行（STM32 -> 模块）：一行一个播报指令，例如 SAY_OBST、SAY_BAT_H、DIG_2、SAY_CM
 * 平台里把同名“串口输入”绑定到对应语音即可。
 *
 * 手动模式：收到动作命令后锁存，15 秒没有新语音命令自动回自动避障；
 *           MODE_AUTO 立即解除；PA15 停车也会解除。
 */
void Voice_Init(void);
void Voice_Say(const char *token);
void Voice_Poll(uint8_t allow_motion);   /* 主循环每轮调用；待机时传 0 */
uint8_t Voice_ManualMode(void);
void Voice_Reset(void);

/* 供主循环回填数据 */
void Voice_SetDistance(float cm);

/* 逐位播报距离：20 -> DIG_2 DIG_0 SAY_CM */
void Voice_SayDistance(float cm);

/* 遇到障碍播报（内部限频，默认 3 秒一次） */
void Voice_ReportObstacle(void);

#endif
