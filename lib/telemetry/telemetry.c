#include "telemetry.h"
#include "usart3.h"
#include "Irobstacle.h"
#include "Delay.h"
#include "light.h"
#include "lightsensor.h"
#include "btlink.h"

/* ======================= 内部状态 ======================= */
static char     s_mode  = 'I';
static float    s_dist  = -1.0f;
static char     s_cmd   = '-';
static uint8_t  s_speed = 0;
static uint8_t  s_speed_setting = 70; /* 手动速度系数设定值（V0~V100，掉电保存）；与自动/循迹速度无关 */
static uint8_t  s_auto_speed_setting = 100; /* 自动调速滑块已移除，固定100兼容旧遥测字段 */
static uint8_t  s_raw_debug;          /* 1 = 循迹探头调试：暂停常规遥测/事件，只由 BT 模块发 L/R 原始值 */
static uint8_t  s_occ_stream;         /* 1 = OCC 感知流：每100ms发紧凑原始帧 O,ms,dist,oL,oR,cmd,spd */
static uint32_t s_last_occ_ms;
static uint8_t  s_auto_scope = 2;   /* 自动范围：0 仅避障 / 1 仅循迹 / 2 循迹+避障 */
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

/* JSON 字符串写入（不含引号，调用处自行加） */
static uint8_t put_str(char *b, uint8_t n, const char *s)
{
    while (*s) { b[n++] = *s++; }
    return n;
}

/* JSON 帧头：{"t":"HH:MM:SS.mmm", */
static uint8_t put_head(char *b, uint8_t n, uint32_t ms)
{
    n = put_str(b, n, "{\"t\":\"");
    n = put_ts(b, n, ms);
    n = put_str(b, n, "\",");
    return n;
}

/* 带方向的事件帧：{"t":"...","e":"OBST","side":"L"}（APP 按 e + side 解析） */
static void send_event(uint32_t ms, const char *what, char side)
{
    char b[72];
    uint8_t n = 0;

    n = put_head(b, n, ms);
    n = put_str(b, n, "\"e\":\"");
    n = put_str(b, n, what);
    n = put_str(b, n, "\",\"side\":\"");
    b[n++] = side;
    n = put_str(b, n, "\"}");
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
}

/* 转弯结束事件：{"t":"...","e":"TURN","dir":"R","deg":90} */
static void send_turn_event(uint32_t ms, char dir, uint32_t mdeg)
{
    char b[72];
    uint8_t n = 0;

    if (s_raw_debug || s_occ_stream) return;
    n = put_head(b, n, ms);
    n = put_str(b, n, "\"e\":\"TURN\",\"dir\":\"");
    b[n++] = dir;
    n = put_str(b, n, "\",\"deg\":");
    n = put_u32(b, n, mdeg / 1000U);
    n = put_str(b, n, "}");
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
}

/* 周期状态帧：
 * {"t":"...","mode":"A","cmd":"F","spd":100,"dist":23.4,
 *  "oL":0,"oR":0,"ang":45,"dir":"R","light":1,"adc":2261} */
static void send_frame(uint32_t ms)
{
    char b[176];
    uint8_t n = 0;

    n = put_head(b, n, ms);
    n = put_str(b, n, "\"mode\":\"");   b[n++] = s_mode;
    n = put_str(b, n, "\",\"cmd\":\"");   b[n++] = s_cmd;
    n = put_str(b, n, "\",\"spd\":");
    n = put_u32(b, n, (uint32_t)s_speed);
    n = put_str(b, n, ",\"vset\":");
    n = put_u32(b, n, (uint32_t)s_speed_setting);
    n = put_str(b, n, ",\"aset\":");
    n = put_u32(b, n, (uint32_t)s_auto_speed_setting);
    n = put_str(b, n, ",\"dist\":");
    n = put_dist(b, n, s_dist);
    n = put_str(b, n, ",\"oL\":");
    b[n++] = (char)('0' + s_prev_l);
    n = put_str(b, n, ",\"oR\":");
    b[n++] = (char)('0' + s_prev_r);
    n = put_str(b, n, ",\"ang\":");
    n = put_u32(b, n, s_angle_mdeg / 1000U);
    n = put_str(b, n, ",\"dir\":\"");
    b[n++] = turn_dir(s_cmd);
    n = put_str(b, n, "\",\"light\":");
    b[n++] = (char)('0' + Light_IsOn());
    n = put_str(b, n, ",\"adc\":");
    n = put_u32(b, n, (uint32_t)LightSensor_Raw());
    n = put_str(b, n, ",\"auto\":");
    b[n++] = (char)('0' + s_auto_scope);
    n = put_str(b, n, "}");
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

    Usart3_WriteLine("{\"e\":\"HELLO\",\"tel\":1,\"period\":200}");
}

void Telemetry_SetMode(char mode)
{
    s_mode = mode;
}

void Telemetry_SetSpeedSetting(uint8_t speed)
{
    s_speed_setting = (speed > 100U) ? 100U : speed;
}

void Telemetry_SetAutoSpeedSetting(uint8_t speed)
{
    s_auto_speed_setting = (speed > 100U) ? 100U : speed;
}

void Telemetry_SetRawDebug(uint8_t enable)
{
    if (enable)
    {
        s_raw_debug = 1;
    }
    else if (s_raw_debug)
    {
        uint32_t now = Usart3_Millis();
        s_raw_debug = 0;
        s_last_tick_ms = now;         /* 恢复正常遥测：重新对齐角度积分/周期帧时间，不补发积压帧 */
        s_last_tx_ms = now;
    }
}

void Telemetry_SetOccStream(uint8_t enable)
{
    if (enable)
    {
        s_occ_stream = 1;
        s_last_occ_ms = Usart3_Millis() - 100U;
    }
    else if (s_occ_stream)
    {
        uint32_t now = Usart3_Millis();
        s_occ_stream = 0;
        s_last_tick_ms = now;
        s_last_tx_ms = now;
    }
}

void Telemetry_SetDistance(float cm)
{
    s_dist = cm;
}

void Telemetry_SetAutoScope(uint8_t scope)
{
    s_auto_scope = (scope > 2) ? 2 : scope;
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

    if (s_raw_debug) return;          /* 循迹调试：不输出普通 JSON，不累计转弯角度 */
    if (s_occ_stream)
    {
        if ((uint32_t)(now - s_last_occ_ms) >= 100U)
        {
            s_last_occ_ms = now;
            {
                char b[96];
                uint8_t n = 0;
                n = put_str(b, n, "O,");
                n = put_u32(b, n, now);
                b[n++] = ',';
                n = put_dist(b, n, s_dist);
                b[n++] = ',';
                b[n++] = (uint8_t)('0' + ((Left_Irobstacle_Get() == 0) ? 1 : 0));
                b[n++] = ',';
                b[n++] = (uint8_t)('0' + ((Right_Irobstacle_Get() == 0) ? 1 : 0));
                b[n++] = ',';
                b[n++] = (uint8_t)s_cmd;
                b[n++] = ',';
                n = put_u32(b, n, (uint32_t)s_speed);
                b[n++] = '\n';
                b[n] = '\0';
                Usart3_Write(b);
            }
        }
        return;
    }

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

        if (l && !s_prev_l) send_event(now, "OBST", 'L');
        if (r && !s_prev_r) send_event(now, "OBST", 'R');
        if (!l && s_prev_l) send_event(now, "CLEAR", 'L');
        if (!r && s_prev_r) send_event(now, "CLEAR", 'R');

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

/* ======================= 查询应答（不占用喇叭） ======================= */
void Telemetry_ReportBattery(uint8_t level, float volts)
{
    char b[96];
    uint8_t n = 0;

    if (s_raw_debug || s_occ_stream) return;
    n = put_head(b, n, Usart3_Millis());
    n = put_str(b, n, "\"e\":\"BATT\",\"level\":");
    n = put_u32(b, n, (uint32_t)level);
    n = put_str(b, n, ",\"volt\":");
    n = put_dist(b, n, volts);
    n = put_str(b, n, "}");
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
}

void Telemetry_ReportDistance(float cm)
{
    char b[72];
    uint8_t n = 0;

    if (s_raw_debug || s_occ_stream) return;
    n = put_head(b, n, Usart3_Millis());
    n = put_str(b, n, "\"e\":\"DIST\",\"cm\":");
    n = put_dist(b, n, cm);
    n = put_str(b, n, "}");
    b[n++] = '\n';
    b[n] = '\0';
    Usart3_Write(b);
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
    BT_TrackDebugTick();             /* 调试模式在电机软启动/避障延时期间也保持 50 ms 采样 */
}
