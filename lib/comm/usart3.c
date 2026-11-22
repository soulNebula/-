#include "usart3.h"
#include <string.h>

/* ======================= 内部参数 ======================= */
#define TXQ_SIZE      256      /* 发送环形缓冲 */
#define RX_LINE_SIZE  40       /* 单行接收最大长度 */

/* ======================= 内部状态 ======================= */
static volatile uint32_t s_ms;                       /* TIM2 1ms 计数 */

static volatile uint8_t  s_txq[TXQ_SIZE];
static volatile uint16_t s_tx_head;                  /* 主线程改 */
static volatile uint16_t s_tx_tail;                  /* 中断改 */

static volatile char    s_rx_line[RX_LINE_SIZE];
static volatile uint8_t s_rx_len;
static volatile char    s_line[RX_LINE_SIZE];
static volatile uint8_t s_line_ready;                /* 1 = 有一整行待取 */

static uint8_t s_inited;

/* =======================================================================
 * 1ms 时基：TIM2（SysTick 被 Delay 的忙等占用，这里另开一个定时器）
 * ======================================================================= */
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        s_ms++;
    }
}

static void Usart3_TimebaseInit(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 72 MHz / 72 = 1 MHz，计 1000 次 = 1 ms */
    TIM_TimeBaseStructure.TIM_Period = 999;
    TIM_TimeBaseStructure.TIM_Prescaler = 71;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM2, ENABLE);
}

/* =======================================================================
 * USART3 中断：收整行 + 发环形缓冲
 * ======================================================================= */
void USART3_IRQHandler(void)
{
    /* ---- 接收 ---- */
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        char c = (char)USART_ReceiveData(USART3);

        if (c == '\n' || c == '\r')
        {
            if (s_rx_len > 0 && !s_line_ready)
            {
                s_rx_line[s_rx_len] = '\0';
                memcpy((void *)s_line, (const void *)s_rx_line, s_rx_len + 1);
                s_line_ready = 1;
            }
            s_rx_len = 0;
        }
        else if (s_rx_len < RX_LINE_SIZE - 1)
        {
            s_rx_line[s_rx_len++] = c;
        }
        else
        {
            s_rx_len = 0;      /* 超长行丢弃 */
        }
    }

    /* ---- 发送 ---- */
    if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
    {
        if (s_tx_tail != s_tx_head)
        {
            USART_SendData(USART3, (uint8_t)s_txq[s_tx_tail]);
            s_tx_tail = (uint16_t)((s_tx_tail + 1) % TXQ_SIZE);
        }
        else
        {
            USART_ITConfig(USART3, USART_IT_TXE, DISABLE);   /* 队列空，关中断 */
        }
    }
}

static void Usart3_UartInit(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PB10 = USART3_TX，复用推挽 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* PB11 = USART3_RX，上拉输入（没插模块时保持高电平，不会误触发） */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &USART_InitStructure);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART3, ENABLE);
    s_tx_head = 0;
    s_tx_tail = 0;
    s_rx_len = 0;
    s_line_ready = 0;
}

/* =======================================================================
 * 对外接口
 * ======================================================================= */
void Usart3_Init(uint32_t baud)
{
    if (s_inited) return;
    s_inited = 1;
    Usart3_TimebaseInit();
    Usart3_UartInit(baud);
}

void Usart3_Write(const char *text)
{
    uint16_t next;

    while (*text)
    {
        next = (uint16_t)((s_tx_head + 1) % TXQ_SIZE);
        if (next == s_tx_tail)
        {
            break;                      /* 队列满：丢弃剩余字符，不阻塞 */
        }
        s_txq[s_tx_head] = (uint8_t)*text++;
        s_tx_head = next;
    }
    USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
}

void Usart3_WriteLine(const char *text)
{
    Usart3_Write(text);
    Usart3_Write("\n");
}

uint8_t Usart3_ReadLine(char *out, uint8_t max_len)
{
    uint8_t i;

    if (!s_line_ready) return 0;

    for (i = 0; i + 1 < max_len && s_line[i] != '\0'; i++)
    {
        out[i] = s_line[i];
    }
    out[i] = '\0';
    s_line_ready = 0;
    return 1;
}

uint32_t Usart3_Millis(void)
{
    return s_ms;
}
