#ifndef __DELAY_H
#define __DELAY_H

void Delay_us(uint32_t us);
/* 1ms 钩子：由上层实现（telemetry），不实现时是空操作 */
void Delay_1ms_Hook(void);
void Delay_ms(uint32_t ms);
void Delay_s(uint32_t s);

#endif
