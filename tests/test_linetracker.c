/* PC 回归：恢复不使用PID的50ms差速+原地转向版本。
 * gcc -std=c11 -Wall -Wextra -Werror -Ilib/sensor tests/test_linetracker.c \
 *     lib/sensor/linetracker.c -o tests/test_linetracker.exe
 */
#include "linetracker.h"
#include <assert.h>
#include <stdio.h>

static LineOutput_t step(uint8_t l, uint8_t r, uint32_t ms, uint8_t speed)
{
    return LineTracker_Update(l, r, ms, speed);
}

static void assert_forward(LineOutput_t o, uint8_t l, uint8_t r)
{
    assert(o.cmd == LINE_CMD_FORWARD);
    assert(o.left_fwd == l && o.right_fwd == r);
    assert(o.left_rev == 0 && o.right_rev == 0);
}

int main(void)
{
    LineOutput_t o;

    /* 11居中：50ms采样，稳定直行。 */
    LineTracker_Reset(1, 1);
    for (uint32_t t = 0; t <= 1000; t += 50)
        assert_forward(step(1, 1, t, 50), 50, 50);

    /* 固定50ms采样：不足50ms即使输入变了也保持上拍输出。 */
    LineTracker_Reset(1, 1);
    o = step(1, 1, 100, 50);
    assert_forward(o, 50, 50);
    o = step(1, 0, 149, 50);
    assert_forward(o, 50, 50);
    o = step(1, 0, 150, 50);                     /* turn=17：内侧33、外侧67 */
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    assert(o.left_rev == 0 && o.right_rev == 0);
    assert(LineTracker_GetLastDir() == -1);
    o = step(1, 1, 199, 50);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    o = step(1, 1, 200, 50);
    assert_forward(o, 50, 50);

    /* 10左侧有线：向左差速；第一拍差速，持续到下一拍仍同侧且累计>=80ms升级原地左转。 */
    LineTracker_Reset(1, 1);
    o = step(1, 0, 0, 50);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    o = step(1, 0, 50, 50);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    o = step(1, 0, 100, 50);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT);
    assert(o.left_fwd == 0 && o.left_rev == 30 && o.right_fwd == 30 && o.right_rev == 0);
    o = step(1, 1, 150, 50);
    assert_forward(o, 50, 50);
    assert(LineTracker_GetLastDir() == -1);      /* 11居中保留方向记忆 */

    /* 01右侧有线：镜像向右差速，持续后直接原地右转（不做PID缓冲）。 */
    LineTracker_Reset(1, 1);
    o = step(0, 1, 0, 50);
    assert(o.cmd == LINE_CMD_STEER_RIGHT && o.left_fwd == 67 && o.right_fwd == 33);
    assert(o.left_rev == 0 && o.right_rev == 0 && LineTracker_GetLastDir() == 1);
    o = step(0, 1, 50, 50);
    assert(o.cmd == LINE_CMD_STEER_RIGHT && o.left_fwd == 67 && o.right_fwd == 33);
    o = step(0, 1, 100, 50);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);
    assert(o.left_fwd == 30 && o.left_rev == 0 && o.right_fwd == 0 && o.right_rev == 30);
    o = step(1, 1, 150, 50);
    assert_forward(o, 50, 50);

    /* 中途换边：连续同侧计时从头开始，不同侧仍先差速。 */
    LineTracker_Reset(1, 1);
    (void)step(0, 1, 0, 50);
    (void)step(0, 1, 50, 50);
    o = step(1, 0, 100, 50);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    o = step(1, 0, 150, 50);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    o = step(1, 0, 200, 50);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT);

    /* 丢线：先直行计时，连续00满300ms才沿最近方向原地找回，不再正反转交替。 */
    LineTracker_Reset(1, 1);
    (void)step(1, 1, 0, 50);
    o = step(0, 1, 50, 50);
    assert(o.cmd == LINE_CMD_STEER_RIGHT && o.left_fwd == 67 && o.right_fwd == 33);
    o = step(1, 1, 100, 50);
    assert_forward(o, 50, 50);
    for (uint32_t t = 150; t < 450; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50); /* t=150丢线起点，未满300ms直行 */
    o = step(0, 0, 450, 50);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT && o.left_fwd == 30 && o.right_rev == 30);
    for (uint32_t t = 500; t < 3150; t += 50)
        assert(step(0, 0, t, 50).cmd == LINE_CMD_PIVOT_RIGHT);
    o = step(0, 0, 3150, 50);
    assert(o.cmd == LINE_CMD_STOP && o.left_fwd == 0 && o.right_fwd == 0);

    /* 最近方向=左：10之后经过11，记忆仍为左；重新捕获非00立即退出。 */
    LineTracker_Reset(1, 1);
    (void)step(1, 0, 0, 50);
    (void)step(1, 1, 50, 50);
    for (uint32_t t = 100; t < 400; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50); /* t=100丢线起点 */
    o = step(0, 0, 400, 50);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT && o.left_rev == 30 && o.right_fwd == 30);
    o = step(1, 1, 450, 50);
    assert_forward(o, 50, 50);
    for (uint32_t t = 500; t < 800; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50); /* t=500重新丢线计时 */
    o = step(0, 0, 800, 50);
    assert(o.cmd == LINE_CMD_PIVOT_LEFT);
    o = step(1, 0, 850, 50);
    assert(o.cmd == LINE_CMD_STEER_LEFT && o.left_fwd == 33 && o.right_fwd == 67);
    o = step(0, 0, 900, 50);
    assert_forward(o, 50, 50);                     /* 重新计时 */

    /* 新丢线未满300ms找到线：计时清零。 */
    LineTracker_Reset(1, 1);
    for (uint32_t t = 0; t < 300; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50);
    o = step(0, 1, 300, 50);
    assert(o.cmd == LINE_CMD_STEER_RIGHT && o.left_fwd == 67 && o.right_fwd == 33);
    o = step(0, 0, 350, 50);
    assert_forward(o, 50, 50);
    for (uint32_t t = 400; t < 650; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50);
    o = step(0, 0, 650, 50);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);

    /* 从未单侧压线：没有方向记忆，默认右找回。 */
    LineTracker_Reset(1, 1);
    for (uint32_t t = 0; t < 300; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50);
    o = step(0, 0, 300, 50);
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);

    /* 停车再启动：清空方向、50ms节拍、丢线计时和硬转状态。 */
    LineTracker_Reset(1, 1);
    for (uint32_t t = 0; t <= 200; t += 50)
        (void)step(0, 1, t, 50);
    LineTracker_Reset(1, 1);
    assert(LineTracker_GetLastDir() == 0);
    assert_forward(step(1, 1, 10, 50), 50, 50);
    for (uint32_t t = 60; t < 360; t += 50)
        assert_forward(step(0, 0, t, 50), 50, 50);
    o = step(0, 0, 360, 50);                       /* 新丢线起点t=60，满300ms */
    assert(o.cmd == LINE_CMD_PIVOT_RIGHT);         /* 旧方向未残留，默认右 */

    puts("linetracker rollback tests: PASS");
    return 0;
}
