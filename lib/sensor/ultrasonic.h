#ifndef __ULTRASONIC_H
#define	__ULTRASONIC_H
#include "stm32f10x.h"
#include "sys.h"
#include "Delay.h"



/* 引脚重映射（2026-12-17）：原 PA0/PA1 疑似受超压影响，改到空闲的 PB5/PC14。
 * PB5 = TRIG（推挽输出 50MHz），PC14 = ECHO（下拉输入）。
 * 注意：PC14 不耐 5V，ECHO 必须经 1kΩ 串联 + 2kΩ 对地分压后再接入。 */
#define		ULTRASONIC_TRIG_GPIO_CLK					RCC_APB2Periph_GPIOB
#define 	ULTRASONIC_TRIG_GPIO_PORT					GPIOB
#define 	ULTRASONIC_TRIG_GPIO_PIN					GPIO_Pin_5
#define		ULTRASONIC_ECHO_GPIO_CLK					RCC_APB2Periph_GPIOC
#define 	ULTRASONIC_ECHO_GPIO_PORT					GPIOC
#define 	ULTRASONIC_ECHO_GPIO_PIN					GPIO_Pin_14

#define 	TRIG_Send  PBout(5)
#define 	ECHO_Reci  PCin(14)


void Ultrasonic_Init(void);
float UltrasonicGetLength(void);
/* 单次触发，不重试：用于固定周期的实时监测，回波无效时立即返回 -1。 */
float Ultrasonic_TryGetLength(void);
 
void OpenTimerForHc(void);
void CloseTimerForHc(void); 
u32 GetEchoTimer(void);
 
#endif
