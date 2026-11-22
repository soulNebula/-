#ifndef __BATTERY_H
#define __BATTERY_H

#include "stm32f10x.h"

/*
 * 电池电压检测：PA5（ADC1_IN5）+ 分压电阻
 *   电池 VM ── R1 ── PA5 ── R2 ── GND
 *   分压比 (R1+R2)/R2 建议 ≥ 6：8.6V → 1.4V 左右，12.6V → 2.1V 左右。
 *   常用组合：10k+2k、10k+2.2k、20k+4.7k、47k+10k、100k+20k。
 *
 * ⚠️ 现在没有分压电阻，默认关闭（0）。PA5 悬空时读数是随机的，
 *    开着会误报电量。接好电阻后：把 BATTERY_ENABLE 改成 1，
 *    并把 BATTERY_R1_K / BATTERY_R2_K 改成你实际用的阻值（单位 kΩ）。
 */
#define BATTERY_ENABLE   0        /* 0 = 不做采集（没接分压时保持 0） */
#define BATTERY_R1_K     10       /* 示例：10k + 2k（接好线再改 1） */
#define BATTERY_R2_K     2

void    Battery_Init(void);
float   Battery_Volts(void);      /* 电池端电压（V） */
uint8_t Battery_Level(void);      /* 0=低 1=中 2=高 3=未接 */

#endif
