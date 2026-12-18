#include "stm32f10x.h"
#include "btlink.h"
#include "robot.h"
#include "usart3.h"
#include "telemetry.h"
#include "ultrasonic.h"
#include "light.h"
#include "speed_store.h"
#include "Irtracking.h"

/* ======================= 可调参数 ======================= */
#define BT_TIMEOUT_MS     2000   /* 手动模式失联保护：2 秒没收到运动命令就刹停并保持接管 */
#define BT_LINE_MAX       24     /* 单行命令最大长度 */
#define BT_SPEED_DEFAULT  70     /* 上电默认速度系数 0~100 */
#define BT_REMOTE_ENABLE  1      /* 0 = 忽略下行命令（只看数据时更安全） */
#define BT_RX_DRAIN_BUDGET 8U    /* 单轮最多连续消费的整行数，防止异常刷屏饿死主循环 */

/* ======================= 内部状态 ======================= */
static volatile uint8_t s_manual;     /* 1 = 手动模式（蓝牙在控制） */
static uint32_t s_last_cmd_ms;        /* 上一次收到命令的时间 */
static uint8_t  s_speed = BT_SPEED_DEFAULT;
static uint8_t  s_auto_speed = 100;   /* 自动调速W已移除；保留固定100以兼容遥测/旧接口，自动按原固定速度运行 */
static uint8_t  s_auto_scope = 2;     /* 自动范围：1 仅循迹 / 2 循迹+避障 */
static uint8_t  s_stopped;            /* 1 = 超时已刹停，等待新的运动命令或显式 A */
static volatile uint8_t s_start_request; /* 待机时收到软件启动请求：0 无 / 1 自动运行 / 2 手动待命 */
static volatile uint8_t s_start_manual;  /* 软件启动是否以“手动待命（已刹停）”进入运行循环 */
static volatile uint8_t s_stop_request;  /* 运行中收到 H：等效再按一次 PA15，退出运行回待机 */
static uint8_t s_track_debug;            /* K1 循迹调试：每 50 ms 上报 L/R 两个探头原始数字电平 */
static uint32_t s_track_debug_next_ms;

/* 执行一条命令（只在主循环里调用，不在中断里动电机）；allow_motion=0 时仅放行非动作命令 */
static void BT_Execute(const char *line, uint8_t allow_motion)
{
#if BT_REMOTE_ENABLE
    char c;
    uint8_t handled = 1;

    /* 跳过行首空白；'#' 开头是注释（例如上位机的说明行） */
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0' || *line == '#') return;

    c = line[0];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');

    /* 待机时只允许查询/配置类命令；F/B/L/R/X/Y/S 不在待机执行，避免上电误动作。
     * V 只是速度配置，不再进入手动，也不会单独驱动电机。 */
    if (!allow_motion && (c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'X' ||
                          c == 'Y' || c == 'S'))
    {
        Usart3_WriteLine("ERR");
        return;
    }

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
        Telemetry_SetSpeedSetting(s_speed);
        SpeedStore_RequestSave(s_speed);                 /* 防抖后写入 Flash，掉电保持；只作用于手动速度 */
        Usart3_WriteLine("OK");
        return;                                          /* 仅调速：不进入手动、不续期失联计时 */

    }

    case 'A':                                            /* 交回自动模式 */
        if (line[1] == 'T' || line[1] == 't')           /* AT... 是模块指令，不在透传链路里误当 A */
        {
            Usart3_WriteLine("ERR");
            return;
        }
        s_manual = 0;
        s_stopped = 0;
        SpeedStore_Flush();                              /* 交回自动前把待保存的手动速度落盘 */
        Light_AutoEnable(1);                             /* 回自动同时恢复自动灯光 */
        Usart3_WriteLine("OK");
        return;

    case 'H':                                            /* 软件停止程序：等效运行中再按一次 PA15，退出到待机 I */
        SpeedStore_Flush();
        if (allow_motion) s_stop_request = 1;
        Usart3_WriteLine("OK");
        return;

    case 'O':                                            /* 手机开关车灯：O1 开灯、O0 关灯；手动覆盖自动灯光 */
        if (line[1] == '1')
        {
            Light_AutoEnable(0);
            Light_On();
            Usart3_WriteLine("OK");
        }
        else if (line[1] == '0')
        {
            Light_AutoEnable(0);
            Light_Off();
            Usart3_WriteLine("OK");
        }
        else
        {
            Usart3_WriteLine("ERR");
        }
        return;                                          /* 不进入手动，不驱动电机 */

    case 'K':                                            /* 循迹模块调试：K1 开启 50 ms 原始电平流，K0 关闭恢复普通遥测 */
        if (line[1] == '1')
        {
            s_track_debug = 1;
            s_track_debug_next_ms = Usart3_Millis();
            Telemetry_SetRawDebug(1);
            Usart3_WriteLine("OK");
        }
        else if (line[1] == '0')
        {
            s_track_debug = 0;
            Telemetry_SetRawDebug(0);
            Usart3_WriteLine("OK");
        }
        else
        {
            Usart3_WriteLine("ERR");
        }
        return;                                          /* 待机/运行均可用，不进入手动、不驱动电机 */

    case 'N':                                            /* OCC 感知流：N1 每100ms发紧凑原始帧，N0 恢复普通JSON */
        if (line[1] == '1')
        {
            Telemetry_SetOccStream(1);
            Usart3_WriteLine("OK");
        }
        else if (line[1] == '0')
        {
            Telemetry_SetOccStream(0);
            Usart3_WriteLine("OK");
        }
        else
        {
            Usart3_WriteLine("ERR");
        }
        return;

    case 'P':                                            /* 心跳：只回复，不启动手动，也不续期失联计时 */
        Usart3_WriteLine("PONG");
        return;

    case 'D':                                            /* 单次测距：立即测一次并回 DIST 事件帧 */
    {
        float d = UltrasonicGetLength();
        Telemetry_SetDistance(d);
        Telemetry_ReportDistance(d);                     /* {"t":"...","e":"DIST","cm":23.4} */
        return;                                          /* 不进入手动模式 */
    }

    case 'T':                                            /* 自动范围 T0 仅避障 / T1 仅循迹 / T2 循迹+避障 */
        if (line[1] >= '1' && line[1] <= '2')
        {
            s_auto_scope = (uint8_t)(line[1] - '0');
            Telemetry_SetAutoScope(s_auto_scope);
            Usart3_WriteLine("OK");
        }
        else
        {
            Usart3_WriteLine("ERR");
        }
        return;                                          /* 不进入手动模式 */

    case 'G':                                            /* 软件启动：G/G0=自动运行，等同按 PA15；G1=手动待命 */
        if (allow_motion)
        {
            Usart3_WriteLine("OK");                      /* 已在运行循环：不重置运行状态 */
            return;
        }
        if (line[1] == '\0' || line[1] == '0' || line[1] == 'A' || line[1] == 'a')
        {
            s_start_manual = 0;
        }
        else if (line[1] == '1' || line[1] == 'M' || line[1] == 'm')
        {
            s_start_manual = 1;
        }
        else
        {
            Usart3_WriteLine("ERR");
            return;
        }
        s_start_request = 1;                             /* 由主循环退出待机；不在解析函数里直接动电机 */
        Usart3_WriteLine("OK");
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

    /* 只有运动/停车命令才进入并续期手动模式；每次新动作都解除刹停锁存。 */
    s_manual = 1;
    s_stopped = 0;
    s_last_cmd_ms = Usart3_Millis();
    Usart3_WriteLine("OK");
#else
    (void)line;   /* 只上报、不接受命令 */
    (void)allow_motion;
#endif
}

/* =======================================================================
 * 对外接口
 * ======================================================================= */
void BT_Init(void)
{
    s_manual = 0;
    s_stopped = 0;
    s_start_request = 0;
    s_start_manual = 0;
    s_stop_request = 0;
    s_track_debug = 0;
    s_track_debug_next_ms = 0;
    Telemetry_SetRawDebug(0);
    Telemetry_SetOccStream(0);
    SpeedStore_Init();
    s_speed = SpeedStore_GetSpeed();  /* 上电恢复上次手动百分比；不影响自动/循迹的固定速度 */
    Telemetry_SetSpeedSetting(s_speed);
    Telemetry_SetAutoSpeedSetting(s_auto_speed);

    Usart3_Init(USART3_BAUD);        /* 重复调用安全，真正初始化只做一次 */
    Usart3_WriteLine("{\"e\":\"LINK\",\"ready\":1}"); /* 只发一次，上位机看到这行说明链路正常 */
}

void BT_Poll(void)
{
    char line[BT_LINE_MAX];
    uint8_t budget = BT_RX_DRAIN_BUDGET;

    /* 1) 一次循环把已到达的整行全部处理完：V60 与紧随其后的 F 在同一轮生效，
     *    不因“每轮只取一行”平白多等一个主循环；FIFO 顺序保持不变（后到的 S 仍会覆盖前面动作）。 */
    while (budget-- && !s_stop_request && Usart3_ReadLine(line, (uint8_t)sizeof(line)))
    {
        if (line[0] != '\0') BT_Execute(line, 1);
    }

    /* 2) 手动模式失联：刹停并保持接管。
     * 不自动切回自动避障，避免 APP 断开/进程被杀后小车自行起步；
     * 只有新的运动命令或显式 A / 下一轮 PA15 启动才解除。 */
    if (s_manual && !s_stopped &&
        (uint32_t)(Usart3_Millis() - s_last_cmd_ms) > BT_TIMEOUT_MS)
    {
        robot_speed(0, 0, 0, 0);
        Telemetry_SetMotion('S', 0);
        s_stopped = 1;
    }
    SpeedStore_Tick();               /* 滑杆稳定 150 ms 后落盘；主循环每轮非阻塞检查 */
}

/* 待机循环专用：清掉上一轮接管状态，只处理 P / D / T / A 等非动作命令，动作命令回 ERR */
void BT_PollIdle(void)
{
    char line[BT_LINE_MAX];
    uint8_t budget = BT_RX_DRAIN_BUDGET;

    s_manual = 0;
    s_stopped = 0;

    while (budget-- && Usart3_ReadLine(line, (uint8_t)sizeof(line)))
    {
        if (line[0] != '\0') BT_Execute(line, 0);
    }
    SpeedStore_Tick();
}

uint8_t BT_ManualMode(void)
{
    return s_manual;
}

/* 语音接管时让出蓝牙手动权，避免蓝牙失联刹停打断正在进行的语音控制。 */
void BT_ReleaseManual(void)
{
    s_manual = 0;
    s_stopped = 0;
}

/* 主循环待机条件里轮询：非 0 表示收到 G/G1 启动请求（不在此处清标志，OnRunStart 统一消费） */
uint8_t BT_TakeStartRequest(void)
{
    if (!s_start_request) return 0;
    return s_start_manual ? 2 : 1;
}

/* 主循环真正进入运行循环前调用：G1 以“手动接管且已刹停”起步，G 保持默认自动运行。 */
void BT_OnRunStart(void)
{
    if (s_start_request && s_start_manual)
    {
        s_manual = 1;
        s_stopped = 0;
        s_last_cmd_ms = Usart3_Millis();
    }
    if (s_start_request && !s_start_manual) Light_AutoEnable(1); /* 自动启动恢复光敏自动灯光 */
    s_start_request = 0;
    s_start_manual = 0;
    s_stop_request = 0;
}

/* 运行循环轮询：1 = 收到 H 软件停止请求（读取后清除）；主循环据此置 g_stop_request 并走 PA15 同一停车路径 */
uint8_t BT_TakeStopRequest(void)
{
    if (!s_stop_request) return 0;
    s_stop_request = 0;
    return 1;
}

uint8_t BT_TrackDebugActive(void)
{
    return s_track_debug;
}

/* 每 50 ms 输出一行原始探头电平：L=PB13 左探头，R=PB12 右探头（1 高电平 / 0 低电平，不做滤波/取反）。 */
void BT_TrackDebugTick(void)
{
    uint32_t now;
    char buf[8];
    uint8_t l;
    uint8_t r;

    if (!s_track_debug) return;
    now = Usart3_Millis();
    if ((int32_t)(now - s_track_debug_next_ms) < 0) return;

    l = (Left_Irtracking_Get() != 0U) ? 1U : 0U;
    r = (Right_Irtracking_Get() != 0U) ? 1U : 0U;
    buf[0] = 'L'; buf[1] = ':'; buf[2] = (char)('0' + l);
    buf[3] = ','; buf[4] = 'R'; buf[5] = ':'; buf[6] = (char)('0' + r); buf[7] = '\0';
    Usart3_WriteLine(buf);

    s_track_debug_next_ms += 50U;
    if ((int32_t)(now - s_track_debug_next_ms) >= 0) s_track_debug_next_ms = now + 50U;
}

uint8_t BT_GetAutoScope(void)
{
    return s_auto_scope;
}

uint8_t BT_GetAutoSpeed(void)
{
    return s_auto_speed;
}
