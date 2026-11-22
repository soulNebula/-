#ifndef __TIMER_H
#define __TIMER_H

#include "stm32f10x.h"

/*
 * 超声波 ECHO 脉宽计时：使用 TIM3，1 个计数 = 1 us。
 * 注意：TIM4 已被电机 PWM 占用（lib/motor/PWM.c），不能再用 TIM4 计时。
 */
void TIM3_Init_Us(void);

void OpenTimerForHc(void);
void CloseTimerForHc(void);
u32 GetEchoTimer(void);

#endif
