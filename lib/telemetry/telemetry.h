#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "stm32f10x.h"

/*
 * 蓝牙遥测（USART3 → HC-05 / JDY-31 → 手机）
 *
 * 每 TELEM_PERIOD_MS 发一帧 JSON，格式见 docs/蓝牙数据协议.md：
 *   {"t":"00:01:23.456","mode":"A","cmd":"F","spd":100,"vset":70,"dist":23.4,
 *    "oL":0,"oR":0,"ang":45,"dir":"R","light":1,"adc":2261}
 *   light = 车灯亮灭(1亮/0灭)，adc = 光敏电阻 ADC 原始值(0~4095)
 * 事件帧（边沿触发）：
 *   {"t":"...","e":"OBST","side":"L"} / CLEAR / {"e":"TURN","dir":"R","deg":90}
 *
 * <t> = HH:MM:SS.mmm，上电起算（例：00:01:23.456），每帧都带。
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

/* 自动范围：0 仅避障 / 1 仅循迹 / 2 循迹+避障，会随周期帧的 "auto" 字段上报 */
void Telemetry_SetAutoScope(uint8_t scope);

/* 最近一次执行的电机指令：'F' 前进 'B' 后退 'L' 左转 'R' 右转
 *                            'X' 原地左旋 'Y' 原地右旋 'S' 停车 '-' 无 */
void Telemetry_SetMotion(char cmd, uint8_t speed);

/* 手动速度系数设定值（蓝牙 Vnn 当前值/掉电恢复值），随周期帧 "vset" 上报；
 * 注意它只影响手动命令的 s_speed，不改变自动/循迹使用的固定速度。 */
void Telemetry_SetSpeedSetting(uint8_t speed);

/* 自动模式速度系数 W0~W100，随周期帧 "aset" 上报；仅影响循迹/自动前进，不改变手动速度 */
void Telemetry_SetAutoSpeedSetting(uint8_t speed);

/* 循迹调试模式：1=暂停周期帧/事件/查询应答（避免占用9600串口），0=恢复正常遥测并重新对齐节拍 */
void Telemetry_SetRawDebug(uint8_t enable);

/* OCC 原始感知流：1=暂停普通 JSON/事件，每100ms发一行 O,ms,dist,oL,oR,cmd,spd；0=恢复正常遥测 */
void Telemetry_SetOccStream(uint8_t enable);

/* 周期调度：主循环里调用，Delay_ms 的 1ms 钩子里也会调用（保证长动作期间不断流） */
void Telemetry_Tick(void);

/* 语音/蓝牙“查询”应答：直接发一帧 JSON 事件到蓝牙串口
 *   {"t":"...","e":"BATT","level":2,"volt":8.10}
 *   {"t":"...","e":"DIST","cm":23.4} */
void Telemetry_ReportBattery(uint8_t level, float volts);
void Telemetry_ReportDistance(float cm);

/* 供 carstate / 业务逻辑读取当前状态 */
char     Telemetry_GetCmd(void);
char     Telemetry_GetMode(void);
float    Telemetry_GetDistance(void);
uint16_t Telemetry_GetAngleDeg(void);
char     Telemetry_GetAngleDir(void);

#endif
