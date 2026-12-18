#include "speed_store.h"
#include "usart3.h"
#include "stm32f10x_flash.h"

#define SPEED_STORE_PAGE_ADDR   0x0800FC00UL  /* 64 KB Flash 的最后一页（1 KB），链接脚本已保留 */
#define SPEED_STORE_SLOTS       512U           /* 1 KB / 2 字节 */
#define SPEED_STORE_MAGIC       0xA500U
#define SPEED_STORE_MASK        0xFF00U
#define SPEED_STORE_DEBOUNCE_MS 150U

static uint16_t s_index;              /* 下一次追加写入的槽位；== SLOTS 表示本页已满 */
static uint8_t  s_persisted = SPEED_STORE_DEFAULT;
static uint8_t  s_pending;
static uint8_t  s_pending_speed;
static uint32_t s_pending_since;
static uint8_t  s_inited;

static uint16_t read_slot(uint16_t index)
{
    return *(volatile uint16_t *)(SPEED_STORE_PAGE_ADDR + ((uint32_t)index * 2UL));
}

static uint8_t record_valid(uint16_t rec)
{
    return (uint8_t)(((rec & SPEED_STORE_MASK) == SPEED_STORE_MAGIC) && ((rec & 0x00FFU) <= 100U));
}

void SpeedStore_Init(void)
{
    uint16_t i;
    uint16_t rec;

    s_index = 0;
    s_persisted = SPEED_STORE_DEFAULT;
    s_pending = 0;
    s_pending_speed = SPEED_STORE_DEFAULT;
    s_pending_since = 0;

    for (i = 0; i < SPEED_STORE_SLOTS; i++)
    {
        rec = read_slot(i);
        if (rec == 0xFFFFU)
        {
            s_index = i;              /* 第一个未编程槽：后续追加到这里 */
            break;
        }
        if (record_valid(rec)) s_persisted = (uint8_t)(rec & 0x00FFU);
        /* 掉电造成的非 0xFFFF 无效半字也视为已占用槽位，向后跳过，不阻塞后续保存。 */
        s_index = (uint16_t)(i + 1U);
    }
    s_inited = 1;
}

uint8_t SpeedStore_GetSpeed(void)
{
    return s_persisted;
}

uint8_t SpeedStore_GetPersisted(void)
{
    return s_persisted;
}

void SpeedStore_RequestSave(uint8_t speed)
{
    if (!s_inited) SpeedStore_Init();
    if (speed > 100U) speed = 100U;

    if (speed == s_persisted)
    {
        s_pending = 0;                 /* 已回到落盘值，无需写 Flash */
        return;
    }
    s_pending = 1;
    s_pending_speed = speed;
    s_pending_since = Usart3_Millis(); /* 每次新值重新计防抖时间 */
}

static uint8_t append_speed(uint8_t speed)
{
    uint16_t rec = (uint16_t)(SPEED_STORE_MAGIC | (uint16_t)speed);
    uint32_t addr;
    FLASH_Status st;
    uint16_t readback;

    FLASH_Unlock();

    if (s_index >= SPEED_STORE_SLOTS)
    {
        /* 512 条写满才擦一次页。擦除后立刻追加当前最新值。 */
        FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
        if (FLASH_ErasePage(SPEED_STORE_PAGE_ADDR) != FLASH_COMPLETE)
        {
            FLASH_Lock();
            return 0;
        }
        s_index = 0;
    }

    addr = SPEED_STORE_PAGE_ADDR + ((uint32_t)s_index * 2UL);
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    st = FLASH_ProgramHalfWord(addr, rec);
    FLASH_Lock();

    readback = read_slot(s_index);
    if (st == FLASH_COMPLETE && readback == rec)
    {
        s_index++;
        s_persisted = speed;
        return 1;
    }

    /* 半字已被改写但不是目标值（例如异常掉电）：跳过这一槽，保留之前已确认的值并允许重试。 */
    if (readback != 0xFFFFU) s_index++;
    return 0;
}

void SpeedStore_Tick(void)
{
    if (!s_pending) return;
    if ((uint32_t)(Usart3_Millis() - s_pending_since) < SPEED_STORE_DEBOUNCE_MS) return;

    if (append_speed(s_pending_speed))
    {
        s_pending = 0;
    }
    else
    {
        s_pending_since = Usart3_Millis(); /* 失败时保留待写值，稍后重试 */
    }
}

void SpeedStore_Flush(void)
{
    if (!s_pending) return;

    if (append_speed(s_pending_speed))
    {
        s_pending = 0;
    }
    else
    {
        s_pending_since = Usart3_Millis();
    }
}
