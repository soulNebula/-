#ifndef __BEEP_H
#define __BEEP_H

#include "stm32f10x.h"

/*
 * 蜂鸣器（PB0，高电平响）
 * 注意：PB0 上原先并联了右灯 LED，灯亮时蜂鸣器跟着响（很吵）。
 * 现已将右灯挪到 PC13，PB0 专供蜂鸣器，默认关闭，只在需要时短鸣。
 */
void Beep_Init(void);
void Beep_On(void);
void Beep_Off(void);

#endif
