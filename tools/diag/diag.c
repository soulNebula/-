/* diag.c —— 裸机自检固件 v2（STM32F103C8，HSI 8MHz，不依赖 SPL）
 *
 * 目的：验证 PA15（按键）在「JTAG 使能 / JTAG 关闭」两种状态下能否被读到。
 *   - 每 10 秒在 SWJ_CFG=000(JTAG+SWD) 和 SWJ_CFG=010(仅SWD) 之间切换一次；
 *   - 每行状态里带 swj= 当前值；
 *   - PA15 每次电平跳变立即打印 EDGE 行。
 *
 * 另外仍支持串口命令驱动电机：f/b/l/r/s，0-9=duty*10，h=帮助。
 *
 * 说明：不调用 SystemInit，运行在 HSI 8MHz（bootloader GO 之后的默认时钟）。
 */
typedef unsigned int u32;

#define REG(a) (*(volatile u32 *)(a))

#define RCC_APB2ENR REG(0x40021018)
#define RCC_APB1ENR REG(0x4002101C)

#define GPIOA_CRH   REG(0x40010804)
#define GPIOA_IDR   REG(0x40010808)
#define GPIOA_ODR   REG(0x4001080C)
#define GPIOB_CRL   REG(0x40010C00)
#define GPIOB_CRH   REG(0x40010C04)
#define GPIOB_IDR   REG(0x40010C08)
#define GPIOB_ODR   REG(0x40010C0C)

#define AFIO_MAPR   REG(0x40010004)

#define USART1_SR   REG(0x40013800)
#define USART1_DR   REG(0x40013804)
#define USART1_BRR  REG(0x40013808)
#define USART1_CR1  REG(0x4001380C)

#define TIM4_CR1    REG(0x40000800)
#define TIM4_EGR    REG(0x40000814)
#define TIM4_CCMR1  REG(0x40000818)
#define TIM4_CCMR2  REG(0x4000081C)
#define TIM4_CCER   REG(0x40000820)
#define TIM4_PSC    REG(0x40000828)
#define TIM4_ARR    REG(0x4000082C)
#define TIM4_CCR1   REG(0x40000834)
#define TIM4_CCR2   REG(0x40000838)
#define TIM4_CCR3   REG(0x4000083C)
#define TIM4_CCR4   REG(0x40000840)

void Reset_Handler(void);

__attribute__((used, section(".isr_vector")))
const u32 g_vectors[2] = { 0x20005000u, (u32)Reset_Handler };

static void uart_putc(char c)
{
    while (!(USART1_SR & (1u << 7))) { }   /* TXE */
    USART1_DR = (u32)(unsigned char)c;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_put_u32(u32 v)
{
    char buf[11];
    int i = 0;
    if (v == 0) { uart_putc('0'); return; }
    while (v) { buf[i++] = (char)('0' + (v % 10)); v /= 10; }
    while (i) uart_putc(buf[--i]);
}

static void delay(volatile u32 n)
{
    while (n--) { __asm volatile ("nop"); }
}

static int uart_getc(void)
{
    if (USART1_SR & (1u << 5)) return (int)(USART1_DR & 0xFF);
    return -1;
}

/* ---- 电机 ---- */
static int g_mode;
static u32 g_duty;

static void motor_apply(void)
{
    u32 d = g_duty;
    if (g_mode == 0)      { TIM4_CCR1 = 0; TIM4_CCR2 = 0; TIM4_CCR3 = 0; TIM4_CCR4 = 0; }
    else if (g_mode == 1) { TIM4_CCR1 = d; TIM4_CCR2 = 0; TIM4_CCR3 = d; TIM4_CCR4 = 0; }
    else if (g_mode == 2) { TIM4_CCR1 = 0; TIM4_CCR2 = d; TIM4_CCR3 = 0; TIM4_CCR4 = d; }
    else if (g_mode == 3) { TIM4_CCR1 = 0; TIM4_CCR2 = 0; TIM4_CCR3 = d; TIM4_CCR4 = 0; }
    else                  { TIM4_CCR1 = d; TIM4_CCR2 = 0; TIM4_CCR3 = 0; TIM4_CCR4 = 0; }
}

static u32 swj_get(void) { return (AFIO_MAPR >> 24) & 7u; }

static void swj_set(u32 v)
{
    AFIO_MAPR = (AFIO_MAPR & ~(7u << 24)) | ((v & 7u) << 24);
}

static void hw_init(void)
{
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 14);  /* AFIO IOPA IOPB USART1 */
    RCC_APB1ENR |= (1u << 2);                                        /* TIM4 */

    /* PA9 = USART1_TX 复用推挽 */
    GPIOA_CRH = (GPIOA_CRH & ~(0xFu << 4)) | (0xBu << 4);
    /* PA11/PA12 避障、PA15 按键：上拉输入 */
    GPIOA_CRH = (GPIOA_CRH & ~(0xFu << 12)) | (0x8u << 12);
    GPIOA_CRH = (GPIOA_CRH & ~(0xFu << 16)) | (0x8u << 16);
    GPIOA_CRH = (GPIOA_CRH & ~(0xFu << 28)) | (0x8u << 28);
    GPIOA_ODR |= (1u << 11) | (1u << 12) | (1u << 15);

    /* PB12/PB13 循迹：上拉输入 */
    GPIOB_CRH = (GPIOB_CRH & ~(0xFFu << 16)) | (0x88u << 16);
    GPIOB_ODR |= (1u << 12) | (1u << 13);

    /* PB6~PB9 = TIM4 CH1~CH4 */
    GPIOB_CRL = (GPIOB_CRL & ~(0xFFu << 24)) | (0xBBu << 24);
    GPIOB_CRH = (GPIOB_CRH & ~(0xFFu << 0))  | (0xBBu << 0);

    USART1_BRR = 0x45;                                  /* 115200 @ 8MHz */
    USART1_CR1 = (1u << 13) | (1u << 3) | (1u << 2);

    TIM4_PSC   = 3;
    TIM4_ARR   = 99;
    TIM4_CCMR1 = 0x6868;
    TIM4_CCMR2 = 0x6868;
    TIM4_CCER  = 0x1111;
    TIM4_EGR   = 1;
    TIM4_CR1   = 1;
    motor_apply();
}

static void report_line(void)
{
    uart_puts("PA15=");
    uart_putc((GPIOA_IDR & (1u << 15)) ? '1' : '0');
    uart_puts(" PB13=");
    uart_putc((GPIOB_IDR & (1u << 13)) ? '1' : '0');
    uart_puts(" PB12=");
    uart_putc((GPIOB_IDR & (1u << 12)) ? '1' : '0');
    uart_puts(" PA11=");
    uart_putc((GPIOA_IDR & (1u << 11)) ? '1' : '0');
    uart_puts(" PA12=");
    uart_putc((GPIOA_IDR & (1u << 12)) ? '1' : '0');
    uart_puts(" swj=");
    uart_put_u32(swj_get());
    uart_puts(" mode=");
    uart_put_u32((u32)g_mode);
    uart_puts(" duty=");
    uart_put_u32(g_duty);
    uart_puts("\r\n");
}

static void handle_cmd(int c)
{
    if (c == 'f') { g_mode = 1; uart_puts("CMD forward\r\n"); }
    else if (c == 'b') { g_mode = 2; uart_puts("CMD back\r\n"); }
    else if (c == 'l') { g_mode = 3; uart_puts("CMD left\r\n"); }
    else if (c == 'r') { g_mode = 4; uart_puts("CMD right\r\n"); }
    else if (c == 's') { g_mode = 0; uart_puts("CMD stop\r\n"); }
    else if (c >= '0' && c <= '9') { g_duty = (u32)(c - '0') * 10; uart_puts("CMD duty\r\n"); }
    else if (c == 'h') { uart_puts("cmds: f/b/l/r/s, 0-9=duty*10, h=help\r\n"); }
    motor_apply();
}

void Reset_Handler(void)
{
    g_mode = 0;
    g_duty = 70;
    hw_init();
    uart_puts("\r\n\r\n=== STM32F103 DIAG v2 (HSI 8MHz, 115200) ===\r\n");
    uart_puts("PA15 edge reporting on; SWJ toggles every ~10s.\r\n");
    uart_puts("swj=0 means JTAG+SWD on, swj=2 means JTAG off / SWD on.\r\n");

    u32 tick = 0;
    int prev = (GPIOA_IDR >> 15) & 1;
    u32 swj_target = 0;

    for (;;) {
        int c;
        while ((c = uart_getc()) >= 0) handle_cmd(c);

        int v = (GPIOA_IDR >> 15) & 1;
        if (v != prev) {
            uart_puts("EDGE PA15=");
            uart_putc(v ? '1' : '0');
            uart_puts(" swj=");
            uart_put_u32(swj_get());
            uart_puts("\r\n");
            prev = v;
        }

        if ((tick % 200u) == 0u) report_line();

        if ((tick % 1000u) == 999u) {
            swj_target = swj_target ? 0u : 2u;
            swj_set(swj_target);
            uart_puts("SWJ_TOGGLE -> ");
            uart_put_u32(swj_get());
            uart_puts("\r\n");
        }

        tick++;
        delay(12000);   /* 约 10ms */
    }
}
