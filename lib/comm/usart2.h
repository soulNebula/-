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
/* 发送原始字节（SU-03T 串口输入协议是二进制帧 AA 55 ... 55 AA） */
void     Usart2_SendBytes(const uint8_t *data, uint8_t len);
uint8_t  Usart2_ReadLine(char *out, uint8_t max_len);

/* 调试用：累计收到的字节数 / 完整行数，用调试器读可判断链路是否通 */
extern volatile uint32_t g_usart2_rx_bytes;
extern volatile uint32_t g_usart2_rx_lines;

#endif
