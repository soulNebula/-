/*
 * 纯 SRAM 诊断例程：在板子待机时由 ST-Link 经 SWD 调用，独立驱动 PA0/PA1 并记录 ECHO。
 * 不调用固件里的 Delay_ms/Telemetry，不依赖中断；代码链接到 0x20002000，结果写到 0x20002400。
 * 目标：MCU 的 GPIOA / TIM3（1 us 计数）与设备固件超声波驱动使用同一组寄存器语义，
 *      仅用于判断 TRIG 是否真正输出、ECHO 是否在规定窗口内给出高电平及脉宽。
 */
typedef unsigned int u32;
typedef unsigned short u16;

#define REG(a) (*(volatile u32 *)(a))

#define GPIOA_CRL    REG(0x40010800u)
#define GPIOA_CRH    REG(0x40010804u)
#define GPIOA_IDR    REG(0x40010808u)
#define GPIOA_ODR    REG(0x4001080Cu)
#define GPIOA_BSRR   REG(0x40010810u)
#define GPIOA_BRR    REG(0x40010814u)

#define TIM3_CR1     REG(0x40000400u)
#define TIM3_EGR     REG(0x40000414u)
#define TIM3_CNT     REG(0x40000424u)
#define TIM3_PSC     REG(0x40000428u)
#define TIM3_ARR     REG(0x4000042Cu)

#define RES          ((volatile u32 *)0x20002400u)
#define TRIALS       10u
#define MAGIC        0x5A10A5C0u
#define BASE_WORDS   64u
#define STRIDE_WORDS 8u

static inline u16 now_us(void)
{
    return (u16)(TIM3_CNT & 0xFFFFu);
}

void probe_entry(void)
{
    u32 i;
    u32 n_rise = 0, n_fall = 0, n_trig_ok = 0, n_idle_high = 0;
    u32 n_rise_timeout = 0, n_fall_timeout = 0;
    u32 saved_crl, saved_odr, saved_psc, saved_arr;

    for (i = 0; i < 256u; i++) RES[i] = 0u;

    saved_crl = GPIOA_CRL;
    saved_odr = GPIOA_ODR;
    saved_psc = TIM3_PSC;
    saved_arr = TIM3_ARR;

    /* PA0 = 推挽输出 50 MHz（TRIG），PA1 = 下拉输入（ECHO）；与固件 Ultrasonic_Init 一致 */
    GPIOA_CRL = (GPIOA_CRL & ~0xFFu) | 0x83u;
    GPIOA_ODR &= ~(1u << 1);
    GPIOA_BSRR = (1u << 16);             /* TRIG 先拉低 */

    /* TIM3: 72 MHz / 72 = 1 MHz，16 位向上计数，用于微秒计时 */
    TIM3_CR1 = 0u;
    TIM3_PSC = 72u - 1u;
    TIM3_ARR = 0xFFFFu;
    TIM3_EGR = 1u;
    TIM3_CNT = 0u;
    TIM3_CR1 = 1u;
    (void)now_us();

    for (i = 0; i < TRIALS; i++)
    {
        u32 b = BASE_WORDS + i * STRIDE_WORDS;
        u32 before = GPIOA_IDR;
        u32 flags = 0u;
        u32 during, odr, after, line;
        u16 t0, pulse, elapsed;

        RES[b + 0u] = before;
        if (before & 2u) { flags |= 1u; n_idle_high++; }

        /* 至少 20 us 的高电平触发；在脉宽结束前回读 IDR/ODR 确认引脚真实为高 */
        t0 = now_us();
        GPIOA_BSRR = 1u;
        while ((u16)(now_us() - t0) < 20u) { }
        pulse = (u16)(now_us() - t0);
        during = GPIOA_IDR;
        odr = GPIOA_ODR;
        RES[b + 1u] = during;
        RES[b + 2u] = odr;
        RES[b + 3u] = pulse;
        if (during & 1u) n_trig_ok++;

        GPIOA_BSRR = (1u << 16);
        after = GPIOA_IDR;
        RES[b + 7u] = after;

        /* 在收到 TRIG 后 30 ms 窗口内等 ECHO 上升沿（HC-SR04 4 m 满量程回波约 23.5 ms） */
        t0 = now_us();
        while ((GPIOA_IDR & 2u) == 0u)
        {
            if ((u16)(now_us() - t0) >= 30000u) break;
        }
        line = GPIOA_IDR;
        elapsed = (u16)(now_us() - t0);
        RES[b + 4u] = elapsed;

        if (line & 2u)
        {
            u16 t1;
            u32 width;
            flags |= 4u;                 /* 见到 ECHO 上升沿 */
            n_rise++;
            t1 = now_us();
            while (GPIOA_IDR & 2u)
            {
                if ((u16)(now_us() - t1) >= 60000u) break;
            }
            width = (u16)(now_us() - t1);
            RES[b + 5u] = width;
            if ((GPIOA_IDR & 2u) == 0u) { flags |= 8u; n_fall++; }
            else                        { flags |= 32u; n_fall_timeout++; }
        }
        else
        {
            flags |= 16u;                /* 30 ms 内 ECHO 从未变高 */
            n_rise_timeout++;
        }

        RES[b + 6u] = flags;

        /* HC-SR04 建议测量周期 >= 60 ms（从一次触发到下一次触发），给余波和内部周期留足时间 */
        t0 = now_us();
        while ((u16)(now_us() - t0) < 60000u) { }
    }

    RES[0] = MAGIC;
    RES[1] = TRIALS;
    RES[2] = n_rise;
    RES[3] = n_fall;
    RES[4] = n_trig_ok;
    RES[5] = n_rise_timeout;
    RES[6] = n_fall_timeout;
    RES[7] = n_idle_high;
    RES[8] = GPIOA_CRL;
    RES[9] = GPIOA_ODR;
    RES[10] = GPIOA_IDR;
    RES[11] = TIM3_CR1;
    RES[12] = TIM3_PSC;
    RES[13] = TIM3_ARR;
    RES[14] = now_us();
    RES[15] = saved_crl;
    RES[16] = saved_odr;
    RES[17] = saved_psc;
    RES[18] = saved_arr;
}
