#include "usart2.h"
#include <string.h>

#define TXQ_SIZE      192
#define RX_LINE_SIZE  40

static volatile uint8_t  s_txq[TXQ_SIZE];
static volatile uint16_t s_tx_head;
static volatile uint16_t s_tx_tail;

static volatile char    s_rx_line[RX_LINE_SIZE];
static volatile uint8_t s_rx_len;
static volatile char    s_line[RX_LINE_SIZE];
static volatile uint8_t s_line_ready;

static uint8_t s_inited;

volatile uint32_t g_usart2_rx_bytes = 0;
volatile uint32_t g_usart2_rx_lines = 0;

void USART2_IRQHandler(void)
{
    /* 接收 */
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        char c = (char)USART_ReceiveData(USART2);

        g_usart2_rx_bytes++;                 /* 调试：累计字节 */

        if (c == '\n' || c == '\r')
        {
            if (s_rx_len > 0 && !s_line_ready)
            {
                s_rx_line[s_rx_len] = '\0';
                memcpy((void *)s_line, (const void *)s_rx_line, s_rx_len + 1);
                s_line_ready = 1;
                g_usart2_rx_lines++;         /* 调试：累计完整行 */
            }
            s_rx_len = 0;
        }
        else if (s_rx_len < RX_LINE_SIZE - 1)
        {
            s_rx_line[s_rx_len++] = c;
        }
        else
        {
            s_rx_len = 0;
        }
    }

    /* 发送 */
    if (USART_GetITStatus(USART2, USART_IT_TXE) != RESET)
    {
        if (s_tx_tail != s_tx_head)
        {
            USART_SendData(USART2, (uint8_t)s_txq[s_tx_tail]);
            s_tx_tail = (uint16_t)((s_tx_tail + 1) % TXQ_SIZE);
        }
        else
        {
            USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
        }
    }
}

void Usart2_Init(uint32_t baud)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    if (s_inited) return;
    s_inited = 1;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA2 = USART2_TX，复用推挽 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA3 = USART2_RX，上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);

    s_tx_head = 0;
    s_tx_tail = 0;
    s_rx_len = 0;
    s_line_ready = 0;
}

void Usart2_Write(const char *text)
{
    uint16_t next;

    while (*text)
    {
        next = (uint16_t)((s_tx_head + 1) % TXQ_SIZE);
        if (next == s_tx_tail) break;      /* 队列满：丢弃，不阻塞 */
        s_txq[s_tx_head] = (uint8_t)*text++;
        s_tx_head = next;
    }
    USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
}

void Usart2_WriteLine(const char *text)
{
    Usart2_Write(text);
    Usart2_Write("\n");
}

void Usart2_SendBytes(const uint8_t *data, uint8_t len)
{
    uint8_t  i;
    uint16_t next;

    for (i = 0; i < len; i++)
    {
        next = (uint16_t)((s_tx_head + 1) % TXQ_SIZE);
        if (next == s_tx_tail) break;      /* 队列满：丢弃，不阻塞 */
        s_txq[s_tx_head] = data[i];
        s_tx_head = next;
    }
    USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
}

uint8_t Usart2_ReadLine(char *out, uint8_t max_len)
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
