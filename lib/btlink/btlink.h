#ifndef __BTLINK_H
#define __BTLINK_H

#include "stm32f10x.h"

/*
 * 蓝牙下行命令（原来 ESP8266 的“网络遥控”职责，现在由蓝牙链路承担）
 *
 * 硬件：HC-05 / JDY-31 接 USART3（PB10 = TX，PB11 = RX），115200 8N1。
 *       本模块只做协议：收整行 -> 解析字母 -> 执行电机动作 + 进入手动模式。
 *       串口收发、时基都在 lib/comm/usart3.c；上报在 lib/telemetry/。
 *
 * 命令（一行一条，大小写都行）：
 *   F 前进 / B 后退 / L 左转 / R 右转 / X 原地左旋 / Y 原地右旋 / S 停车
 *   V0 ~ V100  设置速度系数
 *   A 交回自动避障模式
 *   P 心跳（只回 PONG，不启动手动）
 * 行为：
 *   - 收到 F/B/L/R/X/Y/S/V 就进入“手动模式”，电机由蓝牙端控制；
 *   - 手动模式下 2 秒没有新命令，自动交回自动避障（防止掉线乱跑）；
 *   - 回复：OK / ERR / PONG；上行数据帧以 T,/E,/ # 开头，不会混淆。
 */
void BT_Init(void);

/* 主循环里每轮调用：取命令、处理手动模式超时 */
void BT_Poll(void);

/* 1 = 当前由蓝牙手动控制；0 = 自动避障 */
uint8_t BT_ManualMode(void);

#endif
