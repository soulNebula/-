#ifndef __USART3_H
#define __USART3_H

#include "stm32f10x.h"

/*
 * USART3 公共串口层（PB10 = TX，PB11 = RX）
 *
 * 注意：PB10/PB11 是同一组引脚，同一时刻只能接一个模块：
 *   - 蓝牙 HC-05 / JDY-31（4 针）：115200 8N1 → USART3_BAUD = 115200（本工程默认）
 *     （模块必须用 AT 命令设成 115200，出厂默认是 9600）
 *   - ESP8266（软串口 D5/D6）    ：57600 8N1  → 改回 57600
 * 详见 docs/蓝牙数据协议.md
 *
 * 发送：中断 + 环形缓冲，调用立即返回，不阻塞主循环，也不会拖慢 Delay 的定时时长。
 * 接收：中断收整行，Usart3_ReadLine() 非阻塞取一行。
 * 时基：TIM2 1 ms 计数（Usart3_Millis）。
 */
#define USART3_BAUD     115200U

void     Usart3_Init(uint32_t baud);          /* 重复调用安全（只初始化一次） */
void     Usart3_Write(const char *text);      /* 发送字符串（不阻塞） */
void     Usart3_WriteLine(const char *text);  /* 发送字符串 + '\n' */
uint8_t  Usart3_ReadLine(char *out, uint8_t max_len);  /* 1 = 取到一整行 */
uint32_t Usart3_Millis(void);                 /* 上电以来的毫秒数 */

#endif
