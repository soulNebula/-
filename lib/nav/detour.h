#ifndef __DETOUR_H
#define __DETOUR_H

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 循迹中的超声波逼近监测与绕行路径规划（纯逻辑，不访问 GPIO/定时器）。
 *
 * 距离单位 cm，时间单位 ms。监测器由主循环喂入每一次超声波结果，本身不阻塞。
 * 近距阈值、趋势确认次数以及开环运动标定参数均可在编译时覆盖。
 * ------------------------------------------------------------------------- */

#ifndef DETOUR_DETECT_CM
#define DETOUR_DETECT_CM            50.0f  /* 有效距离 < 50cm 开始计时、蜂鸣 */
#endif
#ifndef DETOUR_SLOW_CM
#define DETOUR_SLOW_CM              30.0f  /* <= 30cm 进入减速/绕行判断 */
#endif
#ifndef DETOUR_CLOSING_EPS_CM
#define DETOUR_CLOSING_EPS_CM       0.3f   /* 小于该回落量视为回波噪声 */
#endif
#ifndef DETOUR_TREND_SAMPLES
#define DETOUR_TREND_SAMPLES        2U     /* 连续下降多少拍，确认“越来越近” */
#endif
#ifndef DETOUR_INVALID_CLEAR_COUNT
#define DETOUR_INVALID_CLEAR_COUNT  3U     /* 连续回波无效多少次后清除监测状态 */
#endif

/* 开环运动参数。本车没有编码器/陀螺仪，只能按标定后的速度把距离/角度换算为时间。
 * 上电值是按现有估算系数给出的起点，首次上车必须按实际地速和45°转角实测修正。 */
#ifndef DETOUR_DRIVE_DUTY
#define DETOUR_DRIVE_DUTY           50U    /* 减速后直行占空比 */
#endif
#ifndef DETOUR_TURN_DUTY
#define DETOUR_TURN_DUTY            70U    /* 原地转向占空比 */
#endif
#ifndef DETOUR_FORWARD_CM_PER_SEC
#define DETOUR_FORWARD_CM_PER_SEC   30.0f  /* 上述直行占空比下的地速 cm/s */
#endif
#ifndef DETOUR_TURN_DEG_PER_SEC
#define DETOUR_TURN_DEG_PER_SEC     126.0f /* 上述转向占空比下的角速度 度/s（180°/s × 70%） */
#endif
#ifndef DETOUR_ANGLE_DEG
#define DETOUR_ANGLE_DEG            45.0f
#endif
#ifndef DETOUR_MAX_PLAN_CM
#define DETOUR_MAX_PLAN_CM          200.0f /* 防止异常距离导致计时溢出 */
#endif

typedef struct
{
    uint8_t  armed;              /* 已检测到 <50cm，计时中 */
    uint8_t  locked;             /* 一次绕行已完成，等待读数 >=50cm 后允许再次触发 */
    uint8_t  invalid_samples;    /* 连续无效回波计数 */
    uint8_t  closing_samples;    /* 连续下降拍数（允许小幅噪声） */
    uint32_t started_ms;         /* 第一次 <50cm 的时刻 */
    uint32_t last_sample_ms;     /* 最近一次有效采样时刻 */
    float    prev_cm;
    float    last_valid_cm;
} DetourMonitor_t;

typedef struct
{
    uint8_t obstacle;            /* 有效监测到 <50cm 障碍物（蜂鸣器提示） */
    uint8_t risk;                /* 连续逼近风险标志 */
    uint8_t trigger;             /* 本次采样触发绕行（进入 <=30cm） */
} DetourObservation_t;

typedef struct
{
    float    car_dist_cm;        /* 转向前实测距离 D */
    uint32_t turn_ms;            /* 每次原地转 45° 的时间 */
    uint32_t half_ms;            /* 行驶 0.5D 的时间 */
    uint32_t full_ms;            /* 行驶 1.0D 的时间 */
    float    path_cm;            /* 三段路程之和 = 2D */
    int8_t   turn_dir[4];        /* 四次45°的方向：右绕 R,L,L,R；左绕 L,R,R,L */
} DetourPlan_t;

void DetourMonitor_Reset(DetourMonitor_t *m);
DetourObservation_t DetourMonitor_Update(DetourMonitor_t *m, float cm, uint32_t now_ms);
/* 绕行完成后调用：仍为近距读数时不再重复触发，直到距离 >=50cm。 */
void DetourMonitor_LockUntilClear(DetourMonitor_t *m);

/* 根据转向前实测 car_dist 和首次避让方向生成运动时间/转向序列；
   side<0 左绕、否则右绕。car_dist<=0、非有限值或超限返回 0。 */
uint8_t Detour_MakePlan(float car_dist_cm, int8_t side, DetourPlan_t *plan);

#endif
