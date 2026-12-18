#include "voice.h"
#include "usart2.h"
#include "usart3.h"      /* 用系统的 1ms 时基 Usart3_Millis（TIM2） */
#include "robot.h"
#include "light.h"
#include "battery.h"
#include "telemetry.h"
#include "ultrasonic.h"
#include <string.h>
#include <stdio.h>

/* ======================= 可调参数 ======================= */
#define VOICE_MANUAL_TIMEOUT_MS  15000   /* 手动锁存：15 秒没新语音命令回自动 */
#define VOICE_OBST_MIN_MS         3000   /* 障碍播报最小间隔 */
#define VOICE_SPEED_MIN             20
#define VOICE_SPEED_MAX            100
#define VOICE_SPEED_STEP            10
#define VOICE_SPEED_DEFAULT         40      /* 语音动作默认40%，比原来的100%明显更慢、减少打滑 */
#define VOICE_MOVE_DISTANCE_CM      50      /* 语音“前进/后退”只走约50cm后自动停 */
#define VOICE_FULL_SPEED_CM_S       40      /* 标定：100%档约40cm/s；40%档约3.1秒走50cm */

/* ======================= 内部状态 ======================= */
static uint8_t  s_allow_motion;   /* 1 = 处于运行状态，动作命令才生效 */
static uint8_t  s_manual;         /* 1 = 语音手动模式锁存 */
static uint32_t s_last_cmd_ms;
static uint8_t  s_speed = VOICE_SPEED_DEFAULT;
static uint8_t  s_timed_move;      /* 1=前进限距中，2=后退限距中；到时间自动刹车并释放手动 */
static uint32_t s_timed_stop_ms;
static float    s_dist = -1.0f;
static uint32_t s_last_obst_ms;

/* ======================= 小工具 ======================= */
static void str_trim(char *s)
{
    char *p = s;
    int len;

    while (*p == ' ' || *p == '\t') p++;
    if (p != s) memmove(s, p, strlen(p) + 1);

    len = (int)strlen(s);
    while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t'))
    {
        s[--len] = '\0';
    }
}

static void manual_refresh(void)
{
    s_manual = 1;
    s_last_cmd_ms = Usart3_Millis();
}

/* ======================= 语音动作 ======================= */
/* 记录当前动作，便于“加速/减速”立刻按新速度重放，而不是等下一句命令 */
static uint8_t s_cur_act;   /* 1=F 2=B 3=L 4=R 5=X 6=Y 0=停 */

static void reapply_action(void)
{
    switch (s_cur_act)
    {
    case 1: makerobo_run(s_speed, 0);        Telemetry_SetMotion('F', s_speed); break;
    case 2: makerobo_back(s_speed, 0);       Telemetry_SetMotion('B', s_speed); break;
    case 3: makerobo_Left(s_speed, 0);       Telemetry_SetMotion('L', s_speed); break;
    case 4: makerobo_Right(s_speed, 0);      Telemetry_SetMotion('R', s_speed); break;
    case 5: makerobo_Spin_Left(s_speed, 0);  Telemetry_SetMotion('X', s_speed); break;
    case 6: makerobo_Spin_Right(s_speed, 0); Telemetry_SetMotion('Y', s_speed); break;
    default: break;
    }
}

static void start_timed_move(uint8_t act)
{
    uint32_t duration_ms = (VOICE_MOVE_DISTANCE_CM * 1000UL * 100UL) /
                           ((uint32_t)VOICE_FULL_SPEED_CM_S * (uint32_t)s_speed);
    if (duration_ms < 500UL) duration_ms = 500UL;
    s_timed_move = act;
    s_timed_stop_ms = Usart3_Millis() + duration_ms;
}

static void on_forward(void)  { s_cur_act = 1; start_timed_move(1); makerobo_run(s_speed, 0);        Telemetry_SetMotion('F', s_speed); manual_refresh(); }
static void on_back(void)     { s_cur_act = 2; start_timed_move(2); makerobo_back(s_speed, 0);       Telemetry_SetMotion('B', s_speed); manual_refresh(); }
static void on_left(void)     { s_timed_move = 0; s_cur_act = 3; makerobo_Left(s_speed, 0);       Telemetry_SetMotion('L', s_speed); manual_refresh(); }
static void on_right(void)    { s_timed_move = 0; s_cur_act = 4; makerobo_Right(s_speed, 0);      Telemetry_SetMotion('R', s_speed); manual_refresh(); }
static void on_spin_l(void)   { s_timed_move = 0; s_cur_act = 5; makerobo_Spin_Left(s_speed, 0);  Telemetry_SetMotion('X', s_speed); manual_refresh(); }
static void on_spin_r(void)   { s_timed_move = 0; s_cur_act = 6; makerobo_Spin_Right(s_speed, 0); Telemetry_SetMotion('Y', s_speed); manual_refresh(); }

static void on_stop(void)
{
    makerobo_brake(0);
    Telemetry_SetMotion('S', 0);
    s_cur_act = 0;
    s_timed_move = 0;
    s_manual = 1;                 /* 停车后保持手动，避免自动避障又把车开走 */
    s_last_cmd_ms = Usart3_Millis();
    Voice_Say("SAY_OK");
}

static void on_spd_up(void)
{
    s_speed = (uint8_t)((s_speed + VOICE_SPEED_STEP > VOICE_SPEED_MAX)
                        ? VOICE_SPEED_MAX : s_speed + VOICE_SPEED_STEP);
    reapply_action();             /* 立刻按新速度重放当前动作 */
    manual_refresh();
}

static void on_spd_dn(void)
{
    s_speed = (uint8_t)((s_speed < VOICE_SPEED_STEP + VOICE_SPEED_MIN)
                        ? VOICE_SPEED_MIN : s_speed - VOICE_SPEED_STEP);
    reapply_action();             /* 立刻按新速度重放当前动作 */
    manual_refresh();
}

static void on_light_on(void)  { Light_AutoEnable(0); Light_On();  Voice_Say("SAY_OK"); }
static void on_light_off(void) { Light_AutoEnable(0); Light_Off(); Voice_Say("SAY_OK"); }

static void on_mode_auto(void)
{
    s_manual = 0;
    Light_AutoEnable(1);      /* 回自动模式：恢复光敏自动灯光 */
    Voice_Say("SAY_AUTO");
}

static void on_mode_manual(void)
{
    manual_refresh();
    Voice_Say("SAY_MANUAL");
}

/* 查询电量：结果走串口（调试口 USART1 + 蓝牙 JSON），不占用喇叭播报 */
static void on_q_bat(void)
{
    uint8_t lv = Battery_Level();
    float   v  = Battery_Volts();
    const char *txt;

    switch (lv)
    {
    case 2:  txt = "high";  break;
    case 1:  txt = "mid";   break;
    case 0:  txt = "low";   break;
    default: txt = "n/a(no divider)"; break;
    }

    printf("battery: level=%u %s, volt=%.2fV\r\n", (unsigned)lv, txt, (double)v);
    Telemetry_ReportBattery(lv, v);
}

/* ======================= SU-03T 串口输入协议（带参数播报） =======================
 * 帧格式：AA 55 <msgno> <param...> 55 AA
 * 平台里把"串口输入"行为按 msgno 绑定播报内容，参数可直接插进播报文本。
 *   msgno 1 = 距离播报（参数 dist：1 字节，单位 cm，整数）
 *   msgno 2 = 距离无效播报（无参数，例如"没有检测到距离"）
 * 注意：这里的 msgno 必须与智能公元平台里配置的编号一致。
 */
#define VOICE_MSG_DIST        1
#define VOICE_MSG_DIST_NONE   2

static void Voice_SendFrame(uint8_t msgno, const uint8_t *param, uint8_t plen)
{
    uint8_t buf[16];
    uint8_t n = 0;
    uint8_t i;

    buf[n++] = 0xAA;
    buf[n++] = 0x55;
    buf[n++] = msgno;
    for (i = 0; i < plen; i++) buf[n++] = param[i];
    buf[n++] = 0x55;
    buf[n++] = 0xAA;

    Usart2_SendBytes(buf, n);
}

/* 查询距离：立即实测一次超声波，把数值按协议发给语音模块播报，
 * 同时保留调试口与蓝牙 JSON 输出，方便对照。 */
static void on_q_dist(void)
{
    float d = UltrasonicGetLength();     /* 先测距，不用缓存值 */

    s_dist = d;                           /* 回填缓存，供遥测/再次查询 */
    Voice_SetDistance(d);

    if (d < 0.0f)
    {
        printf("distance: timeout\r\n");
        Voice_SendFrame(VOICE_MSG_DIST_NONE, 0, 0);
    }
    else
    {
        uint8_t cm = (d > 254.0f) ? 254 : (uint8_t)(d + 0.5f);
        printf("distance: %.2f cm\r\n", (double)d);
        Voice_SendFrame(VOICE_MSG_DIST, &cm, 1);
    }

    Telemetry_ReportDistance(d);          /* 蓝牙 JSON 也发一份 */
}

/* ======================= 命令表（扩展就在这里加一行） ======================= */
typedef struct
{
    const char *token;
    void (*fn)(void);
    uint8_t need_run;     /* 1 = 必须处于运行状态才执行（防止待机时被语音启动） */
} voice_entry_t;

static const voice_entry_t s_table[] =
{
    { "FWD",         on_forward,     1 },
    { "BACK",        on_back,        1 },
    { "LEFT",        on_left,        1 },
    { "RIGHT",       on_right,       1 },
    { "SPIN_L",      on_spin_l,      1 },
    { "SPIN_R",      on_spin_r,      1 },
    { "STOP",        on_stop,        1 },
    { "SPD_UP",      on_spd_up,      0 },
    { "SPD_DN",      on_spd_dn,      0 },
    { "LIGHT_ON",    on_light_on,    0 },
    { "LIGHT_OFF",   on_light_off,   0 },
    { "MODE_AUTO",   on_mode_auto,   0 },
    { "MODE_MANUAL", on_mode_manual, 0 },
    { "Q_BAT",       on_q_bat,       0 },
    { "Q_DIST",      on_q_dist,      0 },
};

#define VOICE_TABLE_LEN  (sizeof(s_table) / sizeof(s_table[0]))

/* ======================= 对外接口 ======================= */
void Voice_Init(void)
{
    s_allow_motion = 0;
    s_manual = 0;
    s_speed = VOICE_SPEED_DEFAULT;
    s_timed_move = 0;
    s_dist = -1.0f;
    s_last_obst_ms = 0;

    Usart2_Init(USART2_BAUD);
}

void Voice_Say(const char *token)
{
    Usart2_WriteLine(token);
}

void Voice_Poll(uint8_t allow_motion)
{
    char line[24];
    uint8_t i;

    s_allow_motion = allow_motion ? 1 : 0;

    if (Usart2_ReadLine(line, (uint8_t)sizeof(line)))
    {
        printf("[VOICE] rx=[%s]\r\n", line);   /* 调试：把收到的命令打到 USART1 */
        str_trim(line);

        if (line[0] != '\0')
        {
            for (i = 0; i < VOICE_TABLE_LEN; i++)
            {
                if (strcmp(line, s_table[i].token) == 0)
                {
                    if (!s_table[i].need_run || s_allow_motion)
                    {
                        s_table[i].fn();
                    }
                    break;
                }
            }
        }
    }

    /* 语音前进/后退限距：走约50cm后自动刹车并交回自动模式，绝不持续跑。 */
    if (s_timed_move && (s_cur_act == 1 || s_cur_act == 2) &&
        (int32_t)(Usart3_Millis() - s_timed_stop_ms) >= 0)
    {
        makerobo_brake(0);
        Telemetry_SetMotion('S', 0);
        s_cur_act = 0;
        s_timed_move = 0;
        s_manual = 1;                 /* 限距停车后保持手动锁存，停稳不立刻自动续跑 */
        s_last_cmd_ms = Usart3_Millis();
    }

    /* 手动锁存超时 -> 回自动避障 */
    if (s_manual && (uint32_t)(Usart3_Millis() - s_last_cmd_ms) > VOICE_MANUAL_TIMEOUT_MS)
    {
        s_manual = 0;
    }
}

uint8_t Voice_ManualMode(void)
{
    return s_manual;
}

void Voice_Reset(void)
{
    s_manual = 0;
    s_allow_motion = 0;
    s_cur_act = 0;
    s_timed_move = 0;
}

void Voice_SetDistance(float cm)
{
    s_dist = cm;
}

void Voice_SayDistance(float cm)
{
    char buf[8];
    char digits[4];
    uint8_t n = 0;
    int v;
    int i;

    if (cm < 0.0f)
    {
        Voice_Say("SAY_DIST_NONE");
        return;
    }

    v = (int)(cm + 0.5f);
    if (v > 999) v = 999;

    if (v == 0)
    {
        Voice_Say("DIG_0");
        Voice_Say("SAY_CM");
        return;
    }

    while (v > 0)
    {
        digits[n++] = (char)('0' + (v % 10));
        v /= 10;
    }

    buf[0] = 'D'; buf[1] = 'I'; buf[2] = 'G'; buf[3] = '_';
    for (i = (int)n - 1; i >= 0; i--)
    {
        buf[4] = digits[i];
        buf[5] = '\0';
        Voice_Say(buf);
    }
    Voice_Say("SAY_CM");
}

void Voice_ReportObstacle(void)
{
    uint32_t now = Usart3_Millis();

    if (s_last_obst_ms == 0 || (uint32_t)(now - s_last_obst_ms) >= VOICE_OBST_MIN_MS)
    {
        s_last_obst_ms = now;
        Voice_Say("SAY_OBST");
    }
}
