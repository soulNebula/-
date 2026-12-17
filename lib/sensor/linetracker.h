#ifndef __LINETRACKER_H
#define __LINETRACKER_H

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 两路数字循迹：只做逻辑和占空比计算，不访问 GPIO / 定时器，便于在 PC 上回归。
 *
 * 输入：左、右探头是否为黑线（1 = 压黑线），当前毫秒时基，以及循迹基础速度。
 * 输出：两轮正/反转占空比（0~100）；由 main.c 统一交给 robot_speed()。
 *
 * 本车已确定为加宽黑线、双探头同时压线居中的安装：
 *   11 = 居中直行；10 = 仅左侧有线；01 = 仅右侧有线；00 = 丢线。
 * 状态每 TRACK_SAMPLE_MS (50ms) 采样一次，两次采样之间保持上一次电机输出。
 * 00 连续保持 TRACK_LOST_CONFIRM_MS (300ms) 后，沿最近一次单侧压线方向
 * 原地找回，不再反向扫描；直到读到非 00 才退出。超时停车作为安全保护。
 * ------------------------------------------------------------------------- */

#ifndef TRACK_CENTER_BOTH_BLACK
#define TRACK_CENTER_BOTH_BLACK    1    /* 本车标定：双黑居中、双白丢线；0 仅供其它接法使用 */
#endif

#ifndef TRACK_SAMPLE_MS
#define TRACK_SAMPLE_MS            50
#endif

#ifndef TRACK_SPEED_SCALE
#define TRACK_SPEED_SCALE         78
#endif

/* 单侧压线：外侧 spd + turn，内侧 spd - turn，保持两轮前进。 */
#ifndef TRACK_TURN_PCT
#define TRACK_TURN_PCT            35
#endif

/* 白白后仍在记忆转向：跨线安装（TRACK_CENTER_BOTH_BLACK=0）的辅助保持。 */
#ifndef TRACK_HOLD_MS
#define TRACK_HOLD_MS             45
#endif
#ifndef TRACK_HOLD_TURN_PCT
#define TRACK_HOLD_TURN_PCT       18
#endif

/* 同一侧持续压线超过该时间：差速升级为原地转向，处理急弯/直角。 */
#ifndef TRACK_HARD_TURN_MS
#define TRACK_HARD_TURN_MS        80
#endif

/* 居中=白白时，双黑视为路口/直角，沿最近方向（无记忆时用默认方向）原地转。 */
#ifndef TRACK_CORNER_DEFAULT_DIR
#define TRACK_CORNER_DEFAULT_DIR  1    /* -1 = 左，+1 = 右 */
#endif
#ifndef TRACK_CORNER_TIMEOUT_MS
#define TRACK_CORNER_TIMEOUT_MS   700
#endif

/* 双黑居中型号：00 连续保持多久才确认丢线（期间保持直行）。 */
#ifndef TRACK_LOST_CONFIRM_MS
#define TRACK_LOST_CONFIRM_MS     300
#endif

/* 确认丢线后沿记忆方向持续原地找回；超过这个总时限仍 00 则停车，避免无限旋转。 */
#ifndef TRACK_RECOVER_TIMEOUT_MS
#define TRACK_RECOVER_TIMEOUT_MS  3000
#endif

/* 从未观察到单侧压线（没有左右方向记忆）时，找回的兜底方向：-1 左 / +1 右。 */
#ifndef TRACK_RECOVER_DEFAULT_DIR
#define TRACK_RECOVER_DEFAULT_DIR  1
#endif

typedef enum
{
    LINE_CMD_STOP = 0,
    LINE_CMD_FORWARD,
    LINE_CMD_STEER_LEFT,
    LINE_CMD_STEER_RIGHT,
    LINE_CMD_PIVOT_LEFT,
    LINE_CMD_PIVOT_RIGHT
} LineCmd_t;

typedef struct
{
    LineCmd_t cmd;
    uint8_t left_fwd;
    uint8_t left_rev;
    uint8_t right_fwd;
    uint8_t right_rev;
} LineOutput_t;

/* 初始化/停车再启动时调用；固定按本车“黑黑居中”标定，并清空方向与丢线记忆。 */
void LineTracker_Reset(uint8_t left_black, uint8_t right_black);
LineOutput_t LineTracker_Update(uint8_t left_black, uint8_t right_black,
                                uint32_t now_ms, uint8_t speed);

/* 当前识别出的居中类型：0 = 白白居中，1 = 黑黑居中（便于诊断显示）。 */
uint8_t LineTracker_GetCenterMode(void);
/* 最近一次 10(左=-1)/01(右=+1) 留下的方向记忆；居中 11 不覆盖，0 = 尚无方向。 */
int8_t LineTracker_GetLastDir(void);

#endif
