#ifndef __USART_H
#define __USART_H

#include "stm32f10x.h"

void USART1_Config(void);

/* printf 重定向：syscall.c 的 _write() 会逐字节调用它 */
int __io_putchar(int ch);

#endif
