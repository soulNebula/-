#ifndef __SPEED_STORE_H
#define __SPEED_STORE_H

#include "stm32f10x.h"

/*
 * 手动遥控速度系数的掉电保存（仅蓝牙/APP 手动摇杆使用的 s_speed，不影响循迹/避障速度）。
 *
 * 存储位置：STM32F103C8 内部 Flash 最后一页 1 KB（0x0800FC00 ~ 0x0800FFFF）。
 * 链接脚本已把程序 FLASH 限制为 63 KB（0x08000000 ~ 0x0800FBFF），不会覆盖本页。
 *
 * 记录格式：每个 uint16_t 槽位 = 0xA500 | speed(0~100)，按槽位顺序追加写入；
 * 掉电时只可能影响正在写的最后一个半字，之前记录仍可恢复。每次修改只做半字编程，
 * 512 个槽写满后才擦除一次页（并写入最新值），避免拖动滑杆频繁擦页造成卡顿和磨损。
 * 写入前做 150 ms 防抖：滑杆拖动中的连续 V 命令只应用当前值，稳定后落盘最终值。
 */

#define SPEED_STORE_DEFAULT 70U

/* 扫描 Flash，恢复上次有效速度；没有记录时返回默认 70。 */
void SpeedStore_Init(void);

/* 上电/复位后应使用的手动速度系数（最近一次成功保存的值，或默认 70）。 */
uint8_t SpeedStore_GetSpeed(void);

/* V 命令设置新速度后调用：与已保存值不同时进入防抖待写状态。 */
void SpeedStore_RequestSave(uint8_t speed);

/* 主循环/BT_Poll 周期调用：待写值稳定超过 150 ms 后追加写入 Flash。 */
void SpeedStore_Tick(void);

/* 有尚未落盘的待写值时立即提交（例如停止/交回自动前；无待写时不写 Flash）。 */
void SpeedStore_Flush(void);

/* 最近一次已成功保存（或扫描恢复）的值，可用于诊断。 */
uint8_t SpeedStore_GetPersisted(void);

#endif
