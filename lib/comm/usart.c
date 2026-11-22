#include "usart.h"

/*
 * USART1：PA9 = TX，PA10 = RX
 * 主要给 printf 调试输出用（接 CH340 后在电脑串口助手看，115200 8N1）。
 * 注意：蓝牙用的是 USART3（lib/comm/usart3.c + lib/btlink/），两者互不影响。
 */
#define USART1_BAUD		115200

void USART1_Config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

	/* PA9 = USART1_TX，复用推挽输出 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* PA10 = USART1_RX，上拉输入 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = USART1_BAUD;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART1, &USART_InitStructure);

	USART_Cmd(USART1, ENABLE);
}

/* 串口发送一个字节（printf 重定向的最底层） */
int __io_putchar(int ch)
{
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
	USART_SendData(USART1, (uint8_t)ch);
	return ch;
}

/*
 * GCC/newlib 下 printf 最终调用 _write() 输出。
 * 这里把它接到 USART1；Keil(ARMCC) 用 Serial.c 里的 fputc，不需要这个。
 */
#ifdef __GNUC__
int _write(int file, char *ptr, int len)
{
	int i;
	(void)file;
	for (i = 0; i < len; i++)
	{
		__io_putchar(ptr[i]);
	}
	return len;
}
#endif
