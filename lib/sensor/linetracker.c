#include "linetracker.h"

/*
 * 回退版两路循迹：恢复之前“较顿挫但稳定”的差速+原地转向逻辑。
 * 不使用PID、不使用积分，不做斜率平滑。
 *
 * 方向约定：
 *   只有左探头压线(10) -> 线在车头左侧 -> 向左修正（左慢右快）。
 *   只有右探头压线(01) -> 线在车头右侧 -> 向右修正（左快右慢）。
 *   双黑11居中直行；双白00计时丢线。
 */

static uint8_t  s_center_both_black;
static int8_t   s_last_dir;          /* 最近一次明确方向：仅10/01更新，11不覆盖 */
static int8_t   s_recent_dir;        /* 跨线安装可选：白白后短时记忆 */
static uint32_t s_last_active_ms;
static int8_t   s_same_dir;          /* 连续单侧压线方向 */
static uint32_t s_same_since_ms;
static int8_t   s_hard_dir;          /* 已升级为原地转向的方向 */
static uint8_t  s_corner_active;
static int8_t   s_corner_dir;
static uint32_t s_corner_since_ms;
static uint8_t  s_corner_done;
static uint8_t  s_lost_active;
static uint32_t s_lost_since_ms;
static uint8_t  s_have_sample;
static uint32_t s_last_sample_ms;
static LineOutput_t s_last_output;

static uint8_t clamp100(uint8_t v)
{
    return (uint8_t)(v > 100U ? 100U : v);
}

static uint8_t steer_turn(uint8_t speed, uint8_t pct)
{
    return (uint8_t)(((uint16_t)speed * pct) / 100U);
}

static uint8_t pivot_speed(uint8_t speed)
{
    uint16_t v = ((uint16_t)speed * 60U) / 100U;
    if (v < 30U) v = 30U;
    if (v > 80U) v = 80U;
    return (uint8_t)v;
}

static LineOutput_t out_stop(void)
{
    LineOutput_t o = { LINE_CMD_STOP, 0, 0, 0, 0 };
    return o;
}

static LineOutput_t out_forward(uint8_t speed)
{
    LineOutput_t o = { LINE_CMD_FORWARD, clamp100(speed), 0, clamp100(speed), 0 };
    return o;
}

/* 柔和差速：pct=35正常修正，pct=18跨线模式辅助保持。 */
static LineOutput_t out_steer(int8_t dir, uint8_t speed, uint8_t pct)
{
    uint8_t turn = steer_turn(speed, pct);
    uint8_t outer = clamp100((uint8_t)(speed + turn));
    uint8_t inner = (speed > turn) ? (uint8_t)(speed - turn) : 0U;
    LineOutput_t o;

    if (dir < 0)
    {
        o.cmd = LINE_CMD_STEER_LEFT;
        o.left_fwd = inner;  o.left_rev = 0;
        o.right_fwd = outer; o.right_rev = 0;
    }
    else
    {
        o.cmd = LINE_CMD_STEER_RIGHT;
        o.left_fwd = outer;  o.left_rev = 0;
        o.right_fwd = inner; o.right_rev = 0;
    }
    return o;
}

/* 原地转向：内侧轮反转、外侧轮正转。 */
static LineOutput_t out_pivot(int8_t dir, uint8_t speed)
{
    uint8_t p = pivot_speed(speed);
    LineOutput_t o;

    if (dir < 0)
    {
        o.cmd = LINE_CMD_PIVOT_LEFT;
        o.left_fwd = 0;   o.left_rev = p;
        o.right_fwd = p;  o.right_rev = 0;
    }
    else
    {
        o.cmd = LINE_CMD_PIVOT_RIGHT;
        o.left_fwd = p;   o.left_rev = 0;
        o.right_fwd = 0;  o.right_rev = p;
    }
    return o;
}

static void clear_lost(void)
{
    s_lost_active = 0U;
    s_lost_since_ms = 0U;
}

static void clear_turn_timers(void)
{
    s_same_dir = 0;
    s_same_since_ms = 0U;
    s_hard_dir = 0;
}

void LineTracker_Reset(uint8_t left_black, uint8_t right_black)
{
#if TRACK_CENTER_BOTH_BLACK == 0
    (void)left_black; (void)right_black;
    s_center_both_black = 0U;
#else
    (void)left_black; (void)right_black;
    s_center_both_black = 1U;       /* 本车：双黑居中、双白丢线 */
#endif
    s_last_dir = 0;
    s_recent_dir = 0;
    s_last_active_ms = 0U;
    clear_turn_timers();
    s_corner_active = 0U;
    s_corner_dir = 0;
    s_corner_since_ms = 0U;
    s_corner_done = 0U;
    clear_lost();
    s_have_sample = 0U;
    s_last_sample_ms = 0U;
    s_last_output = out_stop();
}

uint8_t LineTracker_GetCenterMode(void)
{
    return s_center_both_black;
}

int8_t LineTracker_GetLastDir(void)
{
    return s_last_dir;
}

/* 单侧压线：先差速，连续同侧达到硬转阈值后直接升级原地转。 */
static LineOutput_t handle_single(int8_t dir, uint8_t speed, uint32_t now_ms)
{
    clear_lost();
    s_last_dir = dir;
    s_recent_dir = dir;
    s_last_active_ms = now_ms;

    if (s_same_dir != dir)
    {
        s_same_dir = dir;
        s_same_since_ms = now_ms;
        s_hard_dir = 0;
    }

    if (s_hard_dir == dir || (uint32_t)(now_ms - s_same_since_ms) >= TRACK_HARD_TURN_MS)
    {
        s_hard_dir = dir;
        return out_pivot(dir, speed);
    }
    return out_steer(dir, speed, TRACK_TURN_PCT);
}

/* 双黑居中型号：00才调用。300ms内保持直行；之后沿方向记忆持续原地找回。 */
static LineOutput_t handle_lost(uint8_t speed, uint32_t now_ms)
{
    uint32_t elapsed;

    clear_turn_timers();

    if (!s_lost_active)
    {
        s_lost_active = 1U;
        s_lost_since_ms = now_ms;
    }

    elapsed = (uint32_t)(now_ms - s_lost_since_ms);

    if (elapsed < TRACK_LOST_CONFIRM_MS)
        return out_forward(speed);

    if (elapsed >= TRACK_RECOVER_TIMEOUT_MS)
        return out_stop();

    {
        int8_t dir = (s_last_dir != 0) ? s_last_dir : (int8_t)TRACK_RECOVER_DEFAULT_DIR;
        return out_pivot(dir, speed);
    }
}

static LineOutput_t update_sample(uint8_t left_black, uint8_t right_black,
                                  uint32_t now_ms, uint8_t speed)
{
    uint8_t l = left_black ? 1U : 0U;
    uint8_t r = right_black ? 1U : 0U;

    if (speed > 100U) speed = 100U;

    if (l != r)
    {
        int8_t dir = r ? 1 : -1;
        s_corner_active = 0U;
        s_corner_done = 0U;
        return handle_single(dir, speed, now_ms);
    }

    if (s_center_both_black)
    {
        if (l && r)
        {
            clear_lost();
            clear_turn_timers();
            s_recent_dir = 0;
            return out_forward(speed);
        }
        return handle_lost(speed, now_ms);
    }

    /* ---- 可选：跨线安装（居中白白，双黑路口） ---- */
    clear_lost();
    if (l && r)
    {
        clear_turn_timers();
        if (!s_corner_active && !s_corner_done)
        {
            s_corner_active = 1U;
            s_corner_since_ms = now_ms;
            s_corner_dir = (s_last_dir != 0) ? s_last_dir : (int8_t)TRACK_CORNER_DEFAULT_DIR;
        }
        if (s_corner_active)
        {
            if ((uint32_t)(now_ms - s_corner_since_ms) >= TRACK_CORNER_TIMEOUT_MS)
            {
                s_corner_active = 0U;
                s_corner_done = 1U;
                return out_stop();
            }
            return out_pivot(s_corner_dir, speed);
        }
        return out_stop();
    }

    clear_turn_timers();
    s_corner_active = 0U;
    s_corner_done = 0U;
    if (s_recent_dir != 0 &&
        (uint32_t)(now_ms - s_last_active_ms) <= TRACK_HOLD_MS)
        return out_steer(s_recent_dir, speed, TRACK_HOLD_TURN_PCT);
    s_recent_dir = 0;
    return out_forward(speed);
}

LineOutput_t LineTracker_Update(uint8_t left_black, uint8_t right_black,
                                uint32_t now_ms, uint8_t speed)
{
    /* 固定50ms采样；不足50ms沿用上次输出。 */
    if (s_have_sample &&
        (uint32_t)(now_ms - s_last_sample_ms) < TRACK_SAMPLE_MS)
        return s_last_output;

    s_have_sample = 1U;
    s_last_sample_ms = now_ms;
    s_last_output = update_sample(left_black, right_black, now_ms, speed);
    return s_last_output;
}
