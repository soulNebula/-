#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "stm32f10x.h"

/*
 * 蓝牙遥测（USART3 → HC-05 / JDY-31 → 手机）
 *
 * 每 TELEM_PERIOD_MS 发一帧 CSV，格式见 docs/蓝牙数据协议.md：
 *   T,<时间戳>,<mode>,<cmd>,<spd>,<dist>,<oL>,<oR>,<ang>,<dir>
 * 事件帧（边沿触发，不占周期帧位置）：
 *   E,<时间戳>,OBST,L / OBST,R / CLEAR,L / CLEAR,R / TURN,<dir>,<deg>
 *
 * <时间戳> = HH:MM:SS.mmm，上电起算（例：00:01:23.456），每帧都带。
 *
 * 转弯角度是“按时间估算”，不是传感器实测（本车没有陀螺仪/编码器）：
 *   角度 += 角速度(°/ms) × 持续时间(ms) × 速度系数/100
 * 下面的系数按“满速”标定，实测转一圈用时后可据此修正。
 */
#define TELEM_PERIOD_MS        200      /* 周期帧间隔（ms） */
#define TELEM_SPIN_DEG_PER_MS  0.18f    /* 原地旋转(X/Y) 满速 ≈180°/s */
#define TELEM_PIVOT_DEG_PER_MS 0.09f    /* 单轮转弯(L/R) 满速 ≈90°/s  */

void Telemetry_Init(void);

/* 运行模式：'I' 待机 / 'A' 自动避障 / 'M' 蓝牙(网络)手动 / 'S' 已停车 */
void Telemetry_SetMode(char mode);

/* 最近一次超声波距离（cm），< 0 表示超时/没接模块 */
void Telemetry_SetDistance(float cm);

/* 最近一次执行的电机指令：'F' 前进 'B' 后退 'L' 左转 'R' 右转
 *                            'X' 原地左旋 'Y' 原地右旋 'S' 停车 '-' 无 */
void Telemetry_SetMotion(char cmd, uint8_t speed);

/* 周期调度：主循环里调用，Delay_ms 的 1ms 钩子里也会调用（保证长动作期间不断流） */
void Telemetry_Tick(void);

/* 供 carstate / 业务逻辑读取当前状态 */
char     Telemetry_GetCmd(void);
char     Telemetry_GetMode(void);
float    Telemetry_GetDistance(void);
uint16_t Telemetry_GetAngleDeg(void);
char     Telemetry_GetAngleDir(void);

#endif
