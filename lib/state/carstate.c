#include "carstate.h"
#include "usart3.h"
#include "telemetry.h"
#include "Irobstacle.h"

static uint8_t s_speed_scale = 100;

void CarState_FormatTime(char *buf, uint32_t ms)
{
    uint32_t t = ms;
    uint32_t h = t / 3600000UL;
    uint8_t  mi;
    uint8_t  se;
    uint16_t msec;

    if (h > 99UL) h = 99UL;              /* 小时只显示两位 */
    t %= 3600000UL;
    mi = (uint8_t)(t / 60000UL);
    t %= 60000UL;
    se = (uint8_t)(t / 1000UL);
    msec = (uint16_t)(t % 1000UL);

    buf[0]  = (char)('0' + (uint8_t)(h / 10));   /* 小时按两位显示，超过 99 就只取低两位 */
    buf[1]  = (char)('0' + (uint8_t)(h % 10));
    buf[2]  = ':';
    buf[3]  = (char)('0' + mi / 10);
    buf[4]  = (char)('0' + mi % 10);
    buf[5]  = ':';
    buf[6]  = (char)('0' + se / 10);
    buf[7]  = (char)('0' + se % 10);
    buf[8]  = '.';
    buf[9]  = (char)('0' + msec / 100);
    buf[10] = (char)('0' + (msec / 10) % 10);
    buf[11] = (char)('0' + msec % 10);
    buf[12] = '\0';
}

void CarState_SetSpeedScale(uint8_t scale)
{
    s_speed_scale = scale;
}

static uint8_t clamp100(uint16_t v)
{
    return (uint8_t)(v > 100U ? 100U : v);
}

CarState_t CarState_Read(void)
{
    CarState_t st;
    uint16_t c1 = TIM4->CCR1;   /* 左轮前进 */
    uint16_t c2 = TIM4->CCR2;   /* 左轮后退 */
    uint16_t c3 = TIM4->CCR3;   /* 右轮前进 */
    uint16_t c4 = TIM4->CCR4;   /* 右轮后退 */

    st.timestamp_ms = Usart3_Millis();
    CarState_FormatTime(st.time_text, st.timestamp_ms);

    st.speed_scale = s_speed_scale;

    st.pwm_left  = (c1 > c2) ? c1 : c2;
    st.pwm_right = (c3 > c4) ? c3 : c4;

    st.left_speed  = clamp100(st.pwm_left);
    st.right_speed = clamp100(st.pwm_right);

    if (c1 > c2)      st.left_dir = 1;
    else if (c2 > c1) st.left_dir = -1;
    else              st.left_dir = 0;

    if (c3 > c4)      st.right_dir = 1;
    else if (c4 > c3) st.right_dir = -1;
    else              st.right_dir = 0;

    st.left_rpm_est  = (uint16_t)((uint32_t)st.left_speed  * CAR_MOTOR_MAX_RPM / 100U);
    st.right_rpm_est = (uint16_t)((uint32_t)st.right_speed * CAR_MOTOR_MAX_RPM / 100U);

    st.duty_left  = st.left_speed;
    st.duty_right = st.right_speed;

    st.angle_deg = Telemetry_GetAngleDeg();
    st.angle_dir = Telemetry_GetAngleDir();

    st.cmd  = Telemetry_GetCmd();
    st.mode = Telemetry_GetMode();

    st.distance_cm = Telemetry_GetDistance();
    st.obstacle_l  = (uint8_t)((Left_Irobstacle_Get()  == 0) ? 1 : 0);
    st.obstacle_r  = (uint8_t)((Right_Irobstacle_Get() == 0) ? 1 : 0);

    return st;
}
