#include "light.h"

static uint8_t s_auto = 1;   /* 默认允许自动灯光 */

/* 右灯 PC13（GPIOC）、左灯 PB1（GPIOB），两灯同步亮灭。
 * 注意：PB0 已让给蜂鸣器，不再做车灯。 */
#define LIGHT_PORT_L   GPIOB
#define LIGHT_PIN_L    GPIO_Pin_1
#define LIGHT_PORT_R   GPIOC
#define LIGHT_PIN_R    GPIO_Pin_13

void Light_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = LIGHT_PIN_L;
    GPIO_Init(LIGHT_PORT_L, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = LIGHT_PIN_R;
    GPIO_Init(LIGHT_PORT_R, &GPIO_InitStructure);

    Light_Off();          /* 上电默认灭 */
}

void Light_On(void)
{
    GPIO_SetBits(LIGHT_PORT_L, LIGHT_PIN_L);
    GPIO_SetBits(LIGHT_PORT_R, LIGHT_PIN_R);
}

void Light_Off(void)
{
    GPIO_ResetBits(LIGHT_PORT_L, LIGHT_PIN_L);
    GPIO_ResetBits(LIGHT_PORT_R, LIGHT_PIN_R);
}

uint8_t Light_IsOn(void)
{
    return (GPIO_ReadOutputDataBit(LIGHT_PORT_L, LIGHT_PIN_L) == Bit_SET) ? 1 : 0;
}

void Light_AutoEnable(uint8_t enable)
{
    s_auto = enable ? 1 : 0;
}

uint8_t Light_AutoEnabled(void)
{
    return s_auto;
}
