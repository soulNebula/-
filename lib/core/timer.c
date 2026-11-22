#include "timer.h"

/*
 * TIM3 作为超声波 ECHO 脉宽计数器：
 *   72 MHz / 72 = 1 MHz  -> 每个计数 = 1 us
 *   16 位计数器 0~65535  -> 最长可测 65.5 ms 的高电平
 *   HC-SR04 最大量程 4 m 时 ECHO 高电平约 23 ms，够用
 *
 * 这里不用中断，也不占用 TIM4（TIM4 是电机 PWM）。
 */
void TIM3_Init_Us(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

	TIM_TimeBaseStructure.TIM_Period = 0xFFFF;
	TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

	TIM_SetCounter(TIM3, 0);
	TIM_Cmd(TIM3, ENABLE);
}

/* 开始测一次 ECHO 高电平：计数器清零后启动 */
void OpenTimerForHc(void)
{
	TIM_SetCounter(TIM3, 0);
	TIM_Cmd(TIM3, ENABLE);
}

/* 停止计时 */
void CloseTimerForHc(void)
{
	TIM_Cmd(TIM3, DISABLE);
}

/* 读取本次 ECHO 高电平的微秒数 */
u32 GetEchoTimer(void)
{
	u32 t = TIM_GetCounter(TIM3);
	TIM_SetCounter(TIM3, 0);
	return t;
}
