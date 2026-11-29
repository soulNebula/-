#ifndef __LIGHTSENSOR_H
#define __LIGHTSENSOR_H

#include "stm32f10x.h"

/*
 * 光敏传感器（AO 模拟量）→ PA4（ADC1_IN4）
 * 光敏模块 AO 输出接到 PA4，VCC/GND 按模块要求接（5V 或 3.3V，共地）。
 *
 * 读数是 0~4095 的 ADC 原始值：
 *   多数光敏模块：越亮读数越大；如果你的模块相反，
 *   把 LIGHT_SENSOR_INVERT 改成 1 即可。
 */
#define LIGHT_SENSOR_INVERT   1     /* 0 = 亮时数值大；1 = 亮时数值小（本车光敏：暗=4095，故设1）*/
#define LIGHT_DARK_TH         1500  /* 判定“暗”的阈值（0~4095） */
#define LIGHT_DARK_HYST       200   /* 回差，避免临界值反复开关灯 */

void     LightSensor_Init(void);
uint16_t LightSensor_Raw(void);
uint8_t  LightSensor_IsDark(void);  /* 1 = 环境暗（带回差） */

#endif
