/* PC 回归：gcc -std=c11 -Wall -Wextra -Werror -Ilib/nav tests/test_detour.c lib/nav/detour.c -o tests/test_detour.exe */
#include "detour.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    DetourMonitor_t m = {0};
    DetourObservation_t o;
    DetourPlan_t p;

    /* 50cm及以上不算近距障碍；有效 <50cm 才启动计时与蜂鸣提示。 */
    DetourMonitor_Reset(&m);
    o = DetourMonitor_Update(&m, 60.0f, 100);
    assert(!o.obstacle && !o.risk && !o.trigger && !m.armed);
    o = DetourMonitor_Update(&m, 50.0f, 150);
    assert(!o.obstacle && !m.armed);
    o = DetourMonitor_Update(&m, 49.0f, 200);
    assert(o.obstacle && !o.trigger && m.armed);
    assert(m.started_ms == 200 && m.last_sample_ms == 200);
    assert(m.closing_samples == 0);

    /* 每拍都比上次更近（超过0.3cm）：第二拍确认风险，但未到30cm不启动绕行。 */
    o = DetourMonitor_Update(&m, 46.0f, 250);
    assert(o.obstacle && !o.risk && !o.trigger && m.closing_samples == 1);
    o = DetourMonitor_Update(&m, 43.0f, 300);
    assert(o.obstacle && o.risk && !o.trigger && m.closing_samples == 2);
    assert(m.started_ms == 200);
    o = DetourMonitor_Update(&m, 35.0f, 350);
    assert(o.obstacle && o.risk && !o.trigger && m.closing_samples == 3);

    /* <=30cm：事件只由主循环消费一次，立刻触发绕行。 */
    o = DetourMonitor_Update(&m, 29.0f, 400);
    assert(o.obstacle && o.risk && o.trigger);
    assert(m.started_ms == 200 && m.last_sample_ms == 400);
    assert(m.last_valid_cm == 29.0f);

    /* 绕行完成后锁定：仍有近距读数不重复触发；>=50cm过后解锁，下一障碍重新计时。 */
    DetourMonitor_LockUntilClear(&m);
    o = DetourMonitor_Update(&m, 20.0f, 450);
    assert(!o.obstacle && !o.trigger);
    o = DetourMonitor_Update(&m, -1.0f, 500);
    assert(!o.obstacle && !o.trigger);
    o = DetourMonitor_Update(&m, 49.0f, 550);
    assert(!o.obstacle && !o.trigger);
    o = DetourMonitor_Update(&m, 50.0f, 600);
    assert(!o.obstacle && !m.locked && !m.armed);
    o = DetourMonitor_Update(&m, 48.0f, 650);
    assert(o.obstacle && m.armed && m.started_ms == 650);

    /* 新一次运行复位会清掉锁定、方向和计时状态。 */
    DetourMonitor_LockUntilClear(&m);
    assert(m.locked);
    DetourMonitor_Reset(&m);
    assert(!m.locked && !m.armed && m.started_ms == 0 && m.closing_samples == 0);
    o = DetourMonitor_Update(&m, 40.0f, 700);
    assert(o.obstacle && !o.trigger && m.started_ms == 700);

    /* 距离已经进入 <=30cm（首次观测或跳变）：直接作为紧迫风险触发，不等趋势。 */
    DetourMonitor_Reset(&m);
    o = DetourMonitor_Update(&m, 25.0f, 10);
    assert(o.obstacle && o.risk && o.trigger && m.started_ms == 10);
    DetourMonitor_Reset(&m);
    o = DetourMonitor_Update(&m, 30.0f, 20);
    assert(o.obstacle && o.risk && o.trigger && m.started_ms == 20);

    /* 噪声与小抖动：<=0.3cm不打断下降趋势，也不额外累计。 */
    DetourMonitor_Reset(&m);
    (void)DetourMonitor_Update(&m, 40.0f, 0);
    o = DetourMonitor_Update(&m, 35.0f, 50);
    assert(!o.risk && m.closing_samples == 1);
    o = DetourMonitor_Update(&m, 35.1f, 100);       /* 小幅回升，不清零 */
    assert(!o.risk && m.closing_samples == 1);
    o = DetourMonitor_Update(&m, 34.7f, 150);       /* 相对35.1下降0.4，继续累计 */
    assert(o.risk && !o.trigger && m.closing_samples == 2);

    /* 明显变远：趋势清零，不把“先近后远”误算成持续逼近。 */
    DetourMonitor_Reset(&m);
    (void)DetourMonitor_Update(&m, 40.0f, 0);
    (void)DetourMonitor_Update(&m, 35.0f, 50);
    assert(m.closing_samples == 1);
    o = DetourMonitor_Update(&m, 39.0f, 100);
    assert(!o.risk && m.closing_samples == 0);
    o = DetourMonitor_Update(&m, 38.0f, 150);
    assert(!o.risk && m.closing_samples == 1);

    /* 无效回波：短时保持监测/计时；连续3次才清除本次状态，下一有效读数重新计时。 */
    DetourMonitor_Reset(&m);
    (void)DetourMonitor_Update(&m, 45.0f, 0);
    o = DetourMonitor_Update(&m, -1.0f, 50);
    assert(o.obstacle && m.armed && m.invalid_samples == 1);
    o = DetourMonitor_Update(&m, -1.0f, 100);
    assert(o.obstacle && m.armed && m.invalid_samples == 2);
    o = DetourMonitor_Update(&m, 44.0f, 150);       /* 恢复有效，prev仍45 -> 下降 */
    assert(o.obstacle && !o.trigger && m.invalid_samples == 0 && m.closing_samples == 1);
    (void)DetourMonitor_Update(&m, -1.0f, 200);
    (void)DetourMonitor_Update(&m, -1.0f, 250);
    o = DetourMonitor_Update(&m, -1.0f, 300);
    assert(!o.obstacle && !m.armed && m.invalid_samples == 0);
    o = DetourMonitor_Update(&m, 40.0f, 350);
    assert(o.obstacle && !o.risk && m.started_ms == 350);

    /* 路径规划：D=20cm，总路程40cm；右绕R,L,L,R；左绕镜像L,R,R,L。 */
    assert(Detour_MakePlan(20.0f, 1, &p));
    assert(p.car_dist_cm == 20.0f && p.path_cm == 40.0f);
    assert(p.turn_ms == 357);                      /* 45° at 126°/s */
    assert(p.half_ms == 333);                      /* 10cm at 30cm/s */
    assert(p.full_ms == 667);                      /* 20cm at 30cm/s */
    assert(p.turn_dir[0] == 1 && p.turn_dir[1] == -1);
    assert(p.turn_dir[2] == -1 && p.turn_dir[3] == 1);
    assert(Detour_MakePlan(20.0f, -1, &p));
    assert(p.turn_dir[0] == -1 && p.turn_dir[1] == 1);
    assert(p.turn_dir[2] == 1 && p.turn_dir[3] == -1);

    /* 边界：D=30cm时三段路程约2s；异常距离不生成动作。 */
    assert(Detour_MakePlan(30.0f, 1, &p));
    assert(p.path_cm == 60.0f && p.half_ms == 500 && p.full_ms == 1000);
    assert(p.half_ms + p.full_ms + p.half_ms == 2000);
    assert(!Detour_MakePlan(0.0f, 1, &p));
    assert(!Detour_MakePlan(-3.0f, 1, &p));
    assert(!Detour_MakePlan(201.0f, 1, &p));
    assert(!Detour_MakePlan(20.0f, 1, 0));

    puts("detour tests: PASS");
    return 0;
}
