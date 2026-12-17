#include "detour.h"

static DetourObservation_t no_observation(void)
{
    DetourObservation_t o = { 0U, 0U, 0U };
    return o;
}

static void clear_tracking(DetourMonitor_t *m)
{
    m->armed = 0U;
    m->invalid_samples = 0U;
    m->closing_samples = 0U;
    m->prev_cm = 0.0f;
}

void DetourMonitor_Reset(DetourMonitor_t *m)
{
    if (m == 0) return;
    clear_tracking(m);
    m->locked = 0U;
    m->started_ms = 0U;
    m->last_sample_ms = 0U;
    m->last_valid_cm = 0.0f;
}

void DetourMonitor_LockUntilClear(DetourMonitor_t *m)
{
    if (m == 0) return;
    clear_tracking(m);
    m->locked = 1U;
}

DetourObservation_t DetourMonitor_Update(DetourMonitor_t *m, float cm, uint32_t now_ms)
{
    DetourObservation_t o;

    if (m == 0) return no_observation();
    o = no_observation();

    /* 超时/无效回波：不刷新 prev，不打断计时；连续失效才清掉本次监测。
       绕行后的锁定只由 >=50cm 的有效读数解除。 */
    if (cm < 0.0f)
    {
        if (!m->armed) return o;
        if (m->invalid_samples < 255U) m->invalid_samples++;
        if (m->invalid_samples >= DETOUR_INVALID_CLEAR_COUNT)
        {
            clear_tracking(m);
            return o;
        }
        o.obstacle = 1U;
        return o;
    }

    m->invalid_samples = 0U;
    m->last_valid_cm = cm;

    if (cm >= DETOUR_DETECT_CM)
    {
        clear_tracking(m);
        m->locked = 0U;                 /* 已离开/已绕开，允许下一次监测 */
        m->prev_cm = cm;
        return o;
    }

    if (m->locked) return o;            /* 同一次绕行不反复触发 */

    o.obstacle = 1U;

    if (!m->armed)
    {
        m->armed = 1U;
        m->started_ms = now_ms;
        m->last_sample_ms = now_ms;
        m->prev_cm = cm;
        m->closing_samples = 0U;

        /* 首次出现就已经很近：不等趋势确认，直接按紧迫风险处理。 */
        if (cm <= DETOUR_SLOW_CM)
        {
            o.risk = 1U;
            o.trigger = 1U;
        }
        return o;
    }

    m->last_sample_ms = now_ms;

    /* 每次都比上次更近（超过噪声容限）才累计；明显变远则重新计数。
       小幅抖动既不增加也不清零，避免 ADC/回波量化噪声打断趋势。 */
    if (cm < m->prev_cm - DETOUR_CLOSING_EPS_CM)
    {
        if (m->closing_samples < 255U) m->closing_samples++;
    }
    else if (cm > m->prev_cm + DETOUR_CLOSING_EPS_CM)
    {
        m->closing_samples = 0U;
    }
    m->prev_cm = cm;

    if (m->closing_samples >= DETOUR_TREND_SAMPLES)
        o.risk = 1U;

    /* 碰撞风险：已经连续逼近，或不依赖趋势、距离已经进入 <=30cm 的紧迫区。
       任何到达近距区的有效读数都触发一次绕行，避免因回波噪声漏触发。 */
    if (cm <= DETOUR_SLOW_CM)
    {
        o.risk = 1U;
        o.trigger = 1U;
    }
    return o;
}

static uint32_t ms_for_cm(float cm)
{
    float v = (cm * 1000.0f) / DETOUR_FORWARD_CM_PER_SEC + 0.5f;
    if (v < 1.0f) return 1U;
    if (v > 60000.0f) return 60000U;
    return (uint32_t)v;
}

uint8_t Detour_MakePlan(float car_dist_cm, int8_t side, DetourPlan_t *plan)
{
    float t;
    int8_t s;

    if (plan == 0) return 0U;
    if (!(car_dist_cm > 0.0f)) return 0U;
    if (!(car_dist_cm <= DETOUR_MAX_PLAN_CM)) return 0U;

    t = (DETOUR_ANGLE_DEG * 1000.0f) / DETOUR_TURN_DEG_PER_SEC + 0.5f;
    if (t < 1.0f) t = 1.0f;
    if (t > 60000.0f) t = 60000.0f;

    plan->car_dist_cm = car_dist_cm;
    plan->turn_ms = (uint32_t)t;
    plan->half_ms = ms_for_cm(0.5f * car_dist_cm);
    plan->full_ms = ms_for_cm(car_dist_cm);
    plan->path_cm = car_dist_cm * 2.0f;
    s = (side < 0) ? -1 : 1;
    plan->turn_dir[0] = s;           /* 先向避让侧转45° */
    plan->turn_dir[1] = (int8_t)-s;  /* 反打回正 */
    plan->turn_dir[2] = (int8_t)-s;  /* 再往原车道方向偏45° */
    plan->turn_dir[3] = s;           /* 最后回正 */
    return 1U;
}
