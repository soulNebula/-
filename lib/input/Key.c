#include "stm32f10x.h"                  // Device header
#include "Delay.h"

void Key_Init(void)
{
	/* PA15 默认是 JTAG 的 JTDI。JTAG 不关时该脚被外设占用，
	 * GPIO 读到的永远是 JTDI 的内部上拉(高电平)，按键按下也读不到低电平，
	 * 导致程序卡在"等待按键"循环、小车不启动。
	 * 关闭 JTAG、保留 SWD(PA13/PA14 仍可调试)，把 PA15 让给普通 GPIO。 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}

uint8_t Key_GetNum(void)
{
	uint8_t KeyNum = 0;
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == 0)
	{
		Delay_ms(20);
		while (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == 0);
		Delay_ms(20);
		KeyNum = 1;
	}
	return KeyNum;
}
