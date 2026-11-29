#ifndef __LIGHT_H
#define __LIGHT_H

#include "stm32f10x.h"

/*
 * 车灯（PC13=右灯、PB1=左灯，高电平点亮，两灯同步亮灭；PB0 已让给蜂鸣器）
 * 目前只做开/关；以后要调亮度可改成 PWM（换到有定时器的脚）。
 */
void Light_Init(void);
void Light_On(void);
void Light_Off(void);
uint8_t Light_IsOn(void);   /* 1 = 灯亮（读左灯 PB1 状态） */

/* 自动灯光：1 = 允许主循环按光敏自动开关；语音手动开关灯会临时关掉它 */
void Light_AutoEnable(uint8_t enable);
uint8_t Light_AutoEnabled(void);

#endif
