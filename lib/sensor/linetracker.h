#ifndef __LINETRACKER_H
#define __LINETRACKER_H

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * 两路数字循迹（回退版：不使用PID，恢复之前“较顿挫但循迹稳定”的控制）。
 *
 * 本车标定：加宽黑线，双探头同时压线居中：
 *   11 = 居中直行；10 = 仅左侧有线；01 = 仅右侧有线；00 = 丢线。
 * 每 TRACK_SAMPLE_MS (50ms) 采样一次，两次采样之间保持上一次电机输出。
 * 单侧有线：外侧 spd+turn，内侧 spd-turn，两轮前进；
 *           同一侧持续达到 TRACK_HARD_TURN_MS 后升级为原地转。
 * 00 连续保持 TRACK_LOST_CONFIRM_MS (300ms) 后，沿最近一次单侧压线方向
 * 原地找回，直到读到非 00；超过 TRACK_RECOVER_TIMEOUT_MS 停车保护。
 * ------------------------------------------------------------------------- */

#ifndef TRACK_CENTER_BOTH_BLACK
#define TRACK_CENTER_BOTH_BLACK    1
#endif

#ifndef TRACK_SAMPLE_MS
#define TRACK_SAMPLE_MS            50
#endif

#ifndef TRACK_SPEED_SCALE
#define TRACK_SPEED_SCALE          50
#endif

/* 单侧压线：外侧 spd + turn，内侧 spd - turn，保持两轮前进。 */
#ifndef TRACK_TURN_PCT
#define TRACK_TURN_PCT             35
#endif

/* 跨线安装（可选）白白后短时转向保持。 */
#ifndef TRACK_HOLD_MS
#define TRACK_HOLD_MS              45
#endif
#ifndef TRACK_HOLD_TURN_PCT
#define TRACK_HOLD_TURN_PCT        18
#endif

/* 同一侧持续压线超过该时间：差速升级为原地转向。 */
#ifndef TRACK_HARD_TURN_MS
#define TRACK_HARD_TURN_MS         80
#endif

/* 居中=白白时，双黑视为路口/直角，沿最近方向原地转。 */
#ifndef TRACK_CORNER_DEFAULT_DIR
#define TRACK_CORNER_DEFAULT_DIR   1
#endif
#ifndef TRACK_CORNER_TIMEOUT_MS
#define TRACK_CORNER_TIMEOUT_MS    700
#endif

/* 双黑居中型号：00 连续保持多久才确认丢线（期间保持直行）。 */
#ifndef TRACK_LOST_CONFIRM_MS
#define TRACK_LOST_CONFIRM_MS      300
#endif

/* 确认丢线后沿记忆方向持续原地找回；超过总时限仍00则停车。 */
#ifndef TRACK_RECOVER_TIMEOUT_MS
#define TRACK_RECOVER_TIMEOUT_MS   3000
#endif

/* 从未观察到单侧压线时的兜底找回方向：-1左 / +1右。 */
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

void LineTracker_Reset(uint8_t left_black, uint8_t right_black);
LineOutput_t LineTracker_Update(uint8_t left_black, uint8_t right_black,
                                uint32_t now_ms, uint8_t speed);
uint8_t LineTracker_GetCenterMode(void);
/* 最近一次单侧压线方向：左=-1，右=+1；11居中不覆盖。 */
int8_t LineTracker_GetLastDir(void);

#endif
