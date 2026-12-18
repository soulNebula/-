/*
 * 纯 SRAM 诊断例程：在板子待机时由 ST-Link 经 SWD 调用，独立驱动 PB5/PC14 并记录 ECHO。
 * 代码链接到 0x20002000，结果写到 0x20002400。不调用固件函数，不改 Flash。
 * PB5 = TRIG（推挽输出 50MHz）；PC14 = ECHO（下拉输入，外部必须经 1k/2k 分压）。
 * 仅用于判断 TRIG 是否真正输出、ECHO 是否在规定窗口内给出高电平及脉宽。
 */
typedef unsigned int u32;
typedef unsigned short u16;

#define REG(a) (*(volatile u32 *)(a))

#define GPIOB_CRL    REG(0x40010C00u)
#define GPIOB_IDR    REG(0x40010C08u)
#define GPIOB_ODR    REG(0x40010C0Cu)
#define GPIOB_BSRR   REG(0x40010C10u)
#define GPIOC_CRH    REG(0x40011004u)
#define GPIOC_IDR    REG(0x40011008u)
#define GPIOC_ODR    REG(0x4001100Cu)

#define TRIG_MASK    (1u << 5)      /* PB5 */
#define ECHO_MASK    (1u << 14)     /* PC14 */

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
    u32 saved_trig_crl, saved_trig_odr, saved_echo_crh, saved_echo_odr;
    u32 saved_psc, saved_arr;

    for (i = 0; i < 256u; i++) RES[i] = 0u;

    saved_trig_crl = GPIOB_CRL;
    saved_trig_odr = GPIOB_ODR;
    saved_echo_crh = GPIOC_CRH;
    saved_echo_odr = GPIOC_ODR;
    saved_psc = TIM3_PSC;
    saved_arr = TIM3_ARR;

    /* PB5 = 推挽输出 50 MHz（TRIG），只改 CRL 的 bit23:20 */
    GPIOB_CRL = (GPIOB_CRL & ~(0xFu << 20)) | (0x3u << 20);
    GPIOB_BSRR = (TRIG_MASK << 16);      /* TRIG 先拉低 */

    /* PC14 = 下拉输入（ECHO），只改 CRH 的 bit27:24，并清 ODR bit14 */
    GPIOC_CRH = (GPIOC_CRH & ~(0xFu << 24)) | (0x8u << 24);
    GPIOC_ODR &= ~ECHO_MASK;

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
        u32 before = GPIOC_IDR;
        u32 flags = 0u;
        u32 during, odr, after, line;
        u16 t0, pulse, elapsed;

        RES[b + 0u] = before;
        if (before & ECHO_MASK) { flags |= 1u; n_idle_high++; }

        /* 至少 20 us 的高电平触发；在脉宽结束前回读 GPIOB IDR/ODR 确认 PB5 真实为高 */
        t0 = now_us();
        GPIOB_BSRR = TRIG_MASK;
        while ((u16)(now_us() - t0) < 20u) { }
        pulse = (u16)(now_us() - t0);
        during = GPIOB_IDR;
        odr = GPIOB_ODR;
        RES[b + 1u] = during;
        RES[b + 2u] = odr;
        RES[b + 3u] = pulse;
        if (during & TRIG_MASK) n_trig_ok++;

        GPIOB_BSRR = (TRIG_MASK << 16);
        after = GPIOB_IDR;
        RES[b + 7u] = after;

        /* 在收到 TRIG 后 30 ms 窗口内等 PC14 上的 ECHO 上升沿 */
        t0 = now_us();
        while ((GPIOC_IDR & ECHO_MASK) == 0u)
        {
            if ((u16)(now_us() - t0) >= 30000u) break;
        }
        line = GPIOC_IDR;
        elapsed = (u16)(now_us() - t0);
        RES[b + 4u] = elapsed;

        if (line & ECHO_MASK)
        {
            u16 t1;
            u32 width;
            flags |= 4u;                 /* 见到 ECHO 上升沿 */
            n_rise++;
            t1 = now_us();
            while (GPIOC_IDR & ECHO_MASK)
            {
                if ((u16)(now_us() - t1) >= 60000u) break;
            }
            width = (u16)(now_us() - t1);
            RES[b + 5u] = width;
            if ((GPIOC_IDR & ECHO_MASK) == 0u) { flags |= 8u; n_fall++; }
            else                               { flags |= 32u; n_fall_timeout++; }
        }
        else
        {
            flags |= 16u;                /* 30 ms 内 ECHO 从未变高 */
            n_rise_timeout++;
        }

        RES[b + 6u] = flags;

        /* HC-SR04 建议测量周期 >= 60 ms（从一次触发到下一次触发） */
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
    RES[8] = GPIOB_CRL;
    RES[9] = GPIOB_ODR;
    RES[10] = GPIOB_IDR;
    RES[11] = TIM3_CR1;
    RES[12] = TIM3_PSC;
    RES[13] = TIM3_ARR;
    RES[14] = now_us();
    RES[15] = saved_trig_crl;
    RES[16] = saved_trig_odr;
    RES[17] = saved_psc;
    RES[18] = saved_arr;
    RES[19] = GPIOC_CRH;
    RES[20] = GPIOC_IDR;
    RES[21] = GPIOC_ODR;
    RES[22] = saved_echo_crh;
    RES[23] = saved_echo_odr;
}
