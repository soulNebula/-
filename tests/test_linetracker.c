/* PC 回归（默认编译为双黑居中、双白丢线）：
 *   gcc -std=c11 -Wall -Wextra -Werror -Ilib/sensor tests/test_linetracker.c \
 *       lib/sensor/linetracker.c -o tests/test_linetracker.exe
 */
#include "linetracker.h"
#include <assert.h>
#include <stdio.h>

static LineOutput_t step(uint8_t l, uint8_t r, uint32_t ms, uint8_t speed)
{
    return LineTracker_Update(l, r, ms, speed);
}

int main(void)
{
    LineOutput_t o;

    /* 11 是居中：一直直行，不进入丢线计时。 */
    LineTracker_Reset(1, 1);
    assert(LineTracker_GetCenterMode() == 1);
    for (uint32_t t = 0; t <= 2000; t += 50)
    {
        o = step(1, 1, t, 78);
        assert(o.cmd == LINE_CMD_FORWARD && o.left_fwd == 78 && o.right_fwd == 78);
    }

    /* 固定 50ms 采样：两次采样之间即使输入变化也沿用上次输出，下一次采样才更新。 */
    LineTracker_Reset(1, 1);
    o = step(1, 1, 100, 78);
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(1, 0, 149, 78);
    assert(o.cmd == LINE_CMD_FORWARD && o.left_fwd == 78);
    o = step(1, 0, 150, 78);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 51 && o.right_fwd == 100);
    o = step(1, 1, 199, 78);
    assert(o.cmd == LINE_CMD_STEER_LEFT);          /* 未到下一拍，保持旧输出 */
    o = step(1, 1, 200, 78);
    assert(o.cmd == LINE_CMD_FORWARD);             /* 新的采样点 */

    /* 10：左侧有线，向左差速；同一侧持续到下一拍仍存在则升级原地左转。 */
    LineTracker_Reset(1, 1);
    o = step(1, 0, 0, 78);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 51 && o.right_fwd == 100);
    assert(o.left_rev == 0 && o.right_rev == 0);
    assert(LineTracker_GetLastDir() == -1);
    o = step(1, 0, 50, 78);
    assert(o.cmd == LINE_CMD_STEER_LEFT);
    o = step(1, 0, 100, 78);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT && o.left_fwd == 0 && o.left_rev == 46);
    assert(o.right_fwd == 46 && o.right_rev == 0);
    o = step(1, 1, 150, 78);
    assert(o.cmd == LINE_CMD_FORWARD);
    assert(LineTracker_GetLastDir() == -1);        /* 居中11不覆盖方向记忆 */

    /* 01：右侧有线，向右差速并升级原地右转。 */
    LineTracker_Reset(1, 1);
    o = step(0, 1, 0, 78);
    assert(o.cmd == LINE_CMD_STEER_RIGHT && o.left_fwd == 100 && o.right_fwd == 51);
    assert(LineTracker_GetLastDir() == 1);
    o = step(0, 1, 50, 78);
    assert(o.cmd == LINE_CMD_STEER_RIGHT);
    o = step(0, 1, 100, 78);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT && o.left_fwd == 46 && o.right_fwd == 0);
    assert(o.right_rev == 46 && o.left_rev == 0);
    o = step(1, 1, 150, 78);
    assert(o.cmd == LINE_CMD_FORWARD);

    /* 最近方向=右：右侧 01 之后经过 11，记忆不能被 11 覆盖。
       00 首次采样 t=150 起计时；300ms 内保持直行；满 300ms 原地右转。 */
    LineTracker_Reset(1, 1);
    o = step(0, 1, 0, 78);
    assert(o.cmd == LINE_CMD_STEER_RIGHT);
    o = step(1, 1, 50, 78);
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 100, 78);
    assert(o.cmd == LINE_CMD_FORWARD);             /* 00 起计，仍直行 */
    for (uint32_t t = 150; t < 400; t += 50)
    {
        o = step(0, 0, t, 78);
        assert(o.cmd == LINE_CMD_FORWARD);         /* 未满 300ms */
    }
    o = step(0, 0, 400, 78);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT && o.left_fwd == 46);
    assert(o.right_fwd == 0 && o.right_rev == 46);

    /* 同一方向持续找回：经过原来会反向的 900ms 后仍向右，不左右交替。 */
    for (uint32_t t = 450; t <= 3050; t += 50)
    {
        o = step(0, 0, t, 78);
        assert(o.cmd == LINE_CMD_PIVOT_RIGHT);
    }
    /* t=3050 仍在 3000ms 总时限内；t=3100 距开始丢线 t=100 正好 3000ms，停车。 */
    o = step(0, 0, 3100, 78);
    assert(o.cmd == LINE_CMD_STOP && o.left_fwd == 0 && o.right_fwd == 0);
    o = step(0, 0, 3150, 78);
    assert(o.cmd == LINE_CMD_STOP);

    /* 最近方向=左：10 之后即使经过 11，丢线后向左原地找回。 */
    LineTracker_Reset(1, 1);
    (void)step(1, 0, 0, 78);
    (void)step(1, 1, 50, 78);
    o = step(0, 0, 100, 78);                       /* 丢线起点 */
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 350, 78);                       /* 已过 250ms */
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 400, 78);                       /* 满 300ms */
    assert(o.cmd == LINE_CMD_PIVOT_LEFT && o.left_rev == 46 && o.right_fwd == 46);
    o = step(0, 0, 450, 78);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT);

    /* 找回途中重新检测到 11、10 或 01 都立即退出找回。 */
    o = step(1, 1, 500, 78);
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 550, 78);
    assert(o.cmd == LINE_CMD_FORWARD);             /* 新的一轮丢线计时 */
    o = step(0, 0, 850, 78);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT);          /* 仍记得左 */
    o = step(1, 0, 900, 78);
    assert(o.cmd == LINE_CMD_STEER_LEFT);          /* 单侧有线即接管 */
    o = step(0, 0, 950, 78);
    assert(o.cmd == LINE_CMD_FORWARD);             /* 重新计时，不是一丢就转 */

    /* 丢线时间未满 300ms 时重新捕获，计时清零。 */
    LineTracker_Reset(1, 1);
    (void)step(0, 0, 0, 78);                       /* 第 1 次 00 */
    for (uint32_t t = 50; t <= 250; t += 50)
    {
        o = step(0, 0, t, 78);
        assert(o.cmd == LINE_CMD_FORWARD);
    }
    o = step(0, 1, 300, 78);                       /* 重新找到线，记右 */
    assert(o.cmd == LINE_CMD_STEER_RIGHT);
    o = step(0, 0, 350, 78);                       /* 新丢线起点 */
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 650, 78);                       /* 距新起点正好 300ms */
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);

    /* 从未出现单侧压线：没有方向记忆，默认向右找回。 */
    LineTracker_Reset(1, 1);
    for (uint32_t t = 0; t <= 250; t += 50)
    {
        o = step(0, 0, t, 78);
        assert(o.cmd == LINE_CMD_FORWARD);
    }
    o = step(0, 0, 300, 78);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);

    /* 停车再启动：上一轮的方向、找回状态、采样时刻全部清除。 */
    LineTracker_Reset(1, 1);
    (void)step(0, 1, 0, 78);
    LineTracker_Reset(1, 1);
    o = step(1, 1, 10, 78);                        /* 复位后首个新采样立即生效 */
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 60, 78);
    assert(o.cmd == LINE_CMD_FORWARD);
    o = step(0, 0, 360, 78);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);         /* 旧左/右记忆未残留，走默认右 */

    puts("linetracker tests: PASS");
    return 0;
}
