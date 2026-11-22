#include "light.h"

static uint8_t s_auto = 1;   /* 默认允许自动灯光 */

#define LIGHT_PORT   GPIOB
#define LIGHT_PIN    GPIO_Pin_0

void Light_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = LIGHT_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LIGHT_PORT, &GPIO_InitStructure);

    Light_Off();          /* 上电默认灭 */
}

void Light_On(void)
{
    GPIO_SetBits(LIGHT_PORT, LIGHT_PIN);
}

void Light_Off(void)
{
    GPIO_ResetBits(LIGHT_PORT, LIGHT_PIN);
}

void Light_AutoEnable(uint8_t enable)
{
    s_auto = enable ? 1 : 0;
}

uint8_t Light_AutoEnabled(void)
{
    return s_auto;
}
