#include "telemetry.h"
#include "usart3.h"
#include "Irobstacle.h"
#include "Delay.h"

/* ======================= 内部状态 ======================= */
static char     s_mode  = 'I';
static float    s_dist  = -1.0f;
static char     s_cmd   = '-';
static uint8_t  s_speed = 0;
static uint32_t s_angle_mdeg;      /* 当前转弯已转角度，单位：千分之一度 */
static uint32_t s_last_tick_ms;
static uint32_t s_last_tx_ms;
static uint32_t s_start_ms;
static uint8_t  s_prev_l;          /* 上一拍左右避障状态（1 = 触发） */
static uint8_t  s_prev_r;

/* ======================= 格式化小工具（不用 printf，够快） ======================= */
static uint8_t put_u32(char *b, uint8_t n, uint32_t v)
{
    char tmp[10];
    uint8_t i = 0;

    if (v == 0) { b[n++] = '0'; return n; }
    while (v) { tmp[i++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (i) { b[n++] = tmp[--i]; }
    return n;
}

static uint8_t put_dist(char *b, uint8_t n, float cm)
{
    int32_t d10;

    if (cm < 0.0f) { b[n++] = '-'; b[n++] = '1'; return n; }
    d10 = (int32_t)(cm * 10.0f + 0.5f);
    n = put_u32(b, n, (uint32_t)(d10 / 10));
    b[n++] = '.';
    b[n++] = (char)('0' + (d10 % 10));
    return n;
}

/* 时间戳：HH:MM:SS.mmm（上电起算） */
static uint8_t put_ts(char *b, uint8_t n, uint32_t ms)
{
    uint32_t t = ms;
    uint32_t h = t / 3600000UL;
    uint8_t  mi;
    uint8_t  se;
    uint16_t msec;

    t %= 3600000UL;
    mi = (uint8_t)(t / 60000UL);
    t %= 60000UL;
    se = (uint8_t)(t / 1000UL);
    msec = (uint16_t)(t % 1000UL);

    if (h < 10UL) b[n++] = '0';
    n = put_u32(b, n, h);
    b[n++] = ':';
    b[n++] = (char)('0' + mi / 10);
    b[n++] = (char)('0' + mi % 10);
    b[n++] = ':';
    b[n++] = (char)('0' + se / 10);
    b[n++] = (char)('0' + se % 10);
    b[n++] = '.';
    b[n++] = (char)('0' + msec / 100);
    b[n++] = (char)('0' + (msec / 10) % 10);
    b[n++] = (char)('0' + msec % 10);
    return n;
}

static uint8_t is_turn_cmd(char c)
{
    return (uint8_t)(c == 'X' || c == 'Y' || c == 'L' || c == 'R');
}

static char turn_dir(char c)
{
    if (c == 'X' || c == 'L') return 'L';
    if (c == 'Y' || c == 'R') return 'R';
    return '-';
}

static void put_head(char *b, uint8_t *pn, char kind, uint32_t ms)
{
    uint8_t n = 0;
    b[n++] = kind;
    b[n++] = ',';
    n = put_ts(b, n, ms);      /* 每帧都带 HH:MM:SS.mmm 时间戳 */
    b[n++] = ',';
    *pn = n;
}

static void send_event(uint32_t ms, const char *what)
{
    char b[56];
    uint8_t n;

    put_head(b, &n, 'E', ms);
    while (*what) { b[n++] = *what++; }
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
}

static void send_turn_event(uint32_t ms, char dir, uint32_t mdeg)
{
    char b[56];
    uint8_t n;

    put_head(b, &n, 'E', ms);
    b[n++] = 'T'; b[n++] = 'U'; b[n++] = 'R'; b[n++] = 'N'; b[n++] = ',';
    b[n++] = dir;
    b[n++] = ',';
    n = put_u32(b, n, mdeg / 1000U);
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
}

/* 周期状态帧：T,ms,mode,cmd,spd,dist,oL,oR,ang,dir */
static void send_frame(uint32_t ms)
{
    char b[72];
    uint8_t n;

    put_head(b, &n, 'T', ms);
    b[n++] = s_mode;  b[n++] = ',';
    b[n++] = s_cmd;   b[n++] = ',';
    n = put_u32(b, n, (uint32_t)s_speed); b[n++] = ',';
    n = put_dist(b, n, s_dist);          b[n++] = ',';
    b[n++] = (char)('0' + s_prev_l);     b[n++] = ',';
    b[n++] = (char)('0' + s_prev_r);     b[n++] = ',';
    n = put_u32(b, n, s_angle_mdeg / 1000U); b[n++] = ',';
    b[n++] = turn_dir(s_cmd);
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
}

/* ======================= 对外接口 ======================= */
void Telemetry_Init(void)
{
    s_mode = 'I';
    s_dist = -1.0f;
    s_cmd  = '-';
    s_speed = 0;
    s_angle_mdeg = 0;
    s_prev_l = 0;
    s_prev_r = 0;
    s_last_tick_ms = Usart3_Millis();
    s_last_tx_ms   = s_last_tick_ms;
    s_start_ms     = s_last_tick_ms;

    Usart3_WriteLine("#TEL v1,period=200ms");
}

void Telemetry_SetMode(char mode)
{
    s_mode = mode;
}

void Telemetry_SetDistance(float cm)
{
    s_dist = cm;
}

void Telemetry_SetMotion(char cmd, uint8_t speed)
{
    uint32_t now = Usart3_Millis();

    /* 转弯结束：补发一条“本次转了多少度”的事件，然后再清零 */
    if (is_turn_cmd(s_cmd) && !is_turn_cmd(cmd) && s_angle_mdeg > 0)
    {
        send_turn_event(now, turn_dir(s_cmd), s_angle_mdeg);
    }

    if (cmd != s_cmd)
    {
        s_cmd = cmd;
        s_angle_mdeg = 0;
        s_last_tick_ms = now;
    }
    s_speed = speed;
}

void Telemetry_Tick(void)
{
    uint32_t now = Usart3_Millis();
    uint32_t dt  = now - s_last_tick_ms;

    /* ---- 1) 角度积分（只有转弯类指令累加） ---- */
    if (dt)
    {
        s_last_tick_ms = now;

        if (is_turn_cmd(s_cmd))
        {
            float rate = (s_cmd == 'L' || s_cmd == 'R')
                       ? TELEM_PIVOT_DEG_PER_MS : TELEM_SPIN_DEG_PER_MS;

            s_angle_mdeg += (uint32_t)(rate * 1000.0f * (float)dt
                                       * (float)s_speed / 100.0f);
            if (s_angle_mdeg >= 360000U)
            {
                s_angle_mdeg %= 360000U;
            }
        }
        else
        {
            s_angle_mdeg = 0;
        }
    }

    /* ---- 2) 避障触发/解除事件（边沿上报） ---- */
    {
        uint8_t l = (Left_Irobstacle_Get() == 0) ? 1 : 0;
        uint8_t r = (Right_Irobstacle_Get() == 0) ? 1 : 0;

        if (l && !s_prev_l) send_event(now, "OBST,L");
        if (r && !s_prev_r) send_event(now, "OBST,R");
        if (!l && s_prev_l) send_event(now, "CLEAR,L");
        if (!r && s_prev_r) send_event(now, "CLEAR,R");

        s_prev_l = l;
        s_prev_r = r;
    }

    /* ---- 3) 周期帧 ---- */
    if ((uint32_t)(now - s_last_tx_ms) >= TELEM_PERIOD_MS)
    {
        s_last_tx_ms = now;
        send_frame(now);
    }
}

/* ======================= 状态查询接口 ======================= */
char Telemetry_GetCmd(void)   { return s_cmd; }
char Telemetry_GetMode(void)  { return s_mode; }
float Telemetry_GetDistance(void) { return s_dist; }
uint16_t Telemetry_GetAngleDeg(void) { return (uint16_t)(s_angle_mdeg / 1000U); }
char Telemetry_GetAngleDir(void) { return turn_dir(s_cmd); }

/* Delay_ms 的 1ms 钩子：保证后退/旋转等阻塞动作期间也持续上报 */
void Delay_1ms_Hook(void)
{
    Telemetry_Tick();
}
