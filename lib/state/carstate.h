#ifndef __CARSTATE_H
#define __CARSTATE_H

#include "stm32f10x.h"

/*
 * 整车状态快照（给避障逻辑分析用）
 *
 * 用法（在 main.c 的避障/决策逻辑里）：
 *     CarState_t st = Car_GetState();
 *     if (st.distance_cm < 20.0f) { ... }
 *     if (st.left_speed > st.right_speed) { ... }
 *
 * 说明：
 *   - 时间戳是上电起的毫秒数，同时给出 HH:MM:SS.mmm 文本；
 *   - 两轮“转速”没有编码器，是按 PWM 占空比换算的**估算值**（% 和 rpm），
 *     实际转速受电压/负载影响；需要的精确值要加编码器；
 *   - PWM 直接读 TIM4 的 CCR，占空比 = CCR/100（本工程 ARR=99，周期 100 个计数）；
 *   - 转动角度来自 telemetry 的积分估算（见 docs/蓝牙数据协议.md）。
 */
#define CAR_MOTOR_MAX_RPM   200     /* 100% 占空比时的轮速估算(rpm)，按实际电机改 */

typedef struct
{
    /* 时间 */
    uint32_t timestamp_ms;      /* 上电以来毫秒数 */
    char     time_text[13];     /* "HH:MM:SS.mmm" */

    /* 移动速度系数 */
    uint8_t  speed_scale;       /* 超声波距离分级：100 全速 / 50 降速 / 0 急停 */

    /* 两轮速度（0~100）与方向 */
    uint8_t  left_speed;        /* 左轮有效速度 % */
    uint8_t  right_speed;       /* 右轮有效速度 % */
    int8_t   left_dir;          /* +1 前进 / -1 后退 / 0 停 */
    int8_t   right_dir;
    uint16_t left_rpm_est;      /* 估算转速 rpm */
    uint16_t right_rpm_est;

    /* PWM / 占空比 */
    uint16_t pwm_left;          /* TIM4 CH1/CH2 中有效的 CCR（0~100） */
    uint16_t pwm_right;         /* TIM4 CH3/CH4 中有效的 CCR */
    uint8_t  duty_left;         /* 占空比 %（本工程与 CCR 数值相同） */
    uint8_t  duty_right;

    /* 转弯角度 */
    uint16_t angle_deg;         /* 本次转弯已转角度 0~359 */
    char     angle_dir;         /* 'L' / 'R' / '-' */

    /* 当前动作 / 模式 / 传感器 */
    char     cmd;               /* F/B/L/R/X/Y/S/- */
    char     mode;              /* I 待机 / A 自动 / M 手动 / S 停车 */
    float    distance_cm;       /* 超声波距离，< 0 = 无效 */
    uint8_t  obstacle_l;        /* 1 = 左避障触发 */
    uint8_t  obstacle_r;        /* 1 = 右避障触发 */
} CarState_t;

void       CarState_FormatTime(char *buf, uint32_t ms);
void       CarState_SetSpeedScale(uint8_t scale);   /* 主循环算完距离分级后调用 */
CarState_t CarState_Read(void);                     /* 读取一次快照 */

#endif
