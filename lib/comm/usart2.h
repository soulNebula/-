#ifndef __USART2_H
#define __USART2_H

#include "stm32f10x.h"

/*
 * USART2 公共串口层（PA2 = TX，PA3 = RX）
 * 接 SU-03T 语音模块（发送：识别结果；接收：播报指令），9600 8N1。
 *
 * 发送：中断 + 环形缓冲（不阻塞）；接收：中断收整行，Usart2_ReadLine 非阻塞取。
 */
#define USART2_BAUD     9600U

void     Usart2_Init(uint32_t baud);          /* 重复调用安全 */
void     Usart2_Write(const char *text);
void     Usart2_WriteLine(const char *text);
uint8_t  Usart2_ReadLine(char *out, uint8_t max_len);

#endif
