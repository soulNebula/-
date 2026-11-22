#ifndef __ULTRASONIC_H
#define	__ULTRASONIC_H
#include "stm32f10x.h"
#include "sys.h"
#include "Delay.h"



#define		ULTRASONIC_GPIO_CLK								RCC_APB2Periph_GPIOA
#define 	ULTRASONIC_GPIO_PORT							GPIOA
#define 	ULTRASONIC_TRIG_GPIO_PIN					GPIO_Pin_0	
#define 	ULTRASONIC_ECHO_GPIO_PIN					GPIO_Pin_1	
 
#define 	TRIG_Send  PAout(0) 
#define 	ECHO_Reci  PAin(1)


void Ultrasonic_Init(void);
float UltrasonicGetLength(void);
 
void OpenTimerForHc(void);
void CloseTimerForHc(void); 
u32 GetEchoTimer(void);
 
#endif