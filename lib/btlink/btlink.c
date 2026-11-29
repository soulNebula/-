#include "stm32f10x.h"
#include "btlink.h"
#include "robot.h"
#include "usart3.h"
#include "telemetry.h"

/* ======================= 可调参数 ======================= */
#define BT_TIMEOUT_MS     2000   /* 手动模式超时：2 秒没收到命令就回自动避障 */
#define BT_LINE_MAX       24     /* 单行命令最大长度 */
#define BT_SPEED_DEFAULT  70     /* 上电默认速度系数 0~100 */
#define BT_REMOTE_ENABLE  1      /* 0 = 忽略下行命令（只看数据时更安全） */

/* ======================= 内部状态 ======================= */
static volatile uint8_t s_manual;     /* 1 = 手动模式（蓝牙在控制） */
static uint32_t s_last_cmd_ms;        /* 上一次收到命令的时间 */
static uint8_t  s_speed = BT_SPEED_DEFAULT;

/* 执行一条命令（只在主循环里调用，不在中断里动电机） */
static void BT_Execute(const char *line)
{
#if BT_REMOTE_ENABLE
    char c;
    uint8_t handled = 1;

    /* 跳过行首空白；'#' 开头是注释（例如上位机的说明行） */
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0' || *line == '#') return;

    c = line[0];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');

    switch (c)
    {
    case 'F': makerobo_run(s_speed, 0);        Telemetry_SetMotion('F', s_speed); break;
    case 'B': makerobo_back(s_speed, 0);       Telemetry_SetMotion('B', s_speed); break;
    case 'L': makerobo_Left(s_speed, 0);       Telemetry_SetMotion('L', s_speed); break;
    case 'R': makerobo_Right(s_speed, 0);      Telemetry_SetMotion('R', s_speed); break;
    case 'X': makerobo_Spin_Left(s_speed, 0);  Telemetry_SetMotion('X', s_speed); break;
    case 'Y': makerobo_Spin_Right(s_speed, 0); Telemetry_SetMotion('Y', s_speed); break;
    case 'S': robot_speed(0, 0, 0, 0);         Telemetry_SetMotion('S', 0);       break;

    case 'V':                                            /* 速度 V0 ~ V100 */
    {
        int v = 0, i = 1;
        while (line[i] >= '0' && line[i] <= '9') { v = v * 10 + (line[i] - '0'); i++; }
        if (v > 100) v = 100;
        s_speed = (uint8_t)v;
        break;
    }

    case 'A':                                            /* 交回自动模式 */
        s_manual = 0;
        Usart3_WriteLine("OK");
        return;

    case 'P':                                            /* 心跳：只回复，不启动手动 */
        Usart3_WriteLine("PONG");
        if (s_manual) s_last_cmd_ms = Usart3_Millis();
        return;

    default:
        handled = 0;
        break;
    }

    if (!handled)
    {
        Usart3_WriteLine("ERR");
        return;
    }

    /* F/B/L/R/X/Y/S/V 都算“有人在操作”，进入并续期手动模式 */
    s_manual = 1;
    s_last_cmd_ms = Usart3_Millis();
    Usart3_WriteLine("OK");
#else
    (void)line;   /* 只上报、不接受命令 */
#endif
}

/* =======================================================================
 * 对外接口
 * ======================================================================= */
void BT_Init(void)
{
    s_manual = 0;
    s_speed = BT_SPEED_DEFAULT;

    Usart3_Init(USART3_BAUD);        /* 重复调用安全，真正初始化只做一次 */
    Usart3_WriteLine("{\"e\":\"LINK\",\"ready\":1}"); /* 只发一次，上位机看到这行说明链路正常 */
}

void BT_Poll(void)
{
    char line[BT_LINE_MAX];

    /* 1) 取一行命令（中断里已经收好，这里非阻塞） */
    if (Usart3_ReadLine(line, (uint8_t)sizeof(line)))
    {
        if (line[0] != '\0') BT_Execute(line);
    }

    /* 2) 手动模式超时 -> 交回自动避障 */
    if (s_manual && (uint32_t)(Usart3_Millis() - s_last_cmd_ms) > BT_TIMEOUT_MS)
    {
        s_manual = 0;
    }
}

uint8_t BT_ManualMode(void)
{
    return s_manual;
}
