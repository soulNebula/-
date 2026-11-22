#ifndef __SYS_H
#define __SYS_H

#include "stm32f10x.h"

#define BITBAND(addr, bitnum) \
    (((addr) & 0xF0000000) + 0x2000000 + (((addr) & 0xFFFFF) << 5) + ((bitnum) << 2))

#define MEM_ADDR(addr)          *((volatile unsigned long *)(addr))
#define BIT_ADDR(addr, bitnum)  MEM_ADDR(BITBAND(addr, bitnum))

/* GPIO 输出数据寄存器（ODR）地址 */
#define GPIOA_ODR_Addr  (GPIOA_BASE + 12)   /* 0x4001080C */
#define GPIOB_ODR_Addr  (GPIOB_BASE + 12)   /* 0x40010C0C */
#define GPIOC_ODR_Addr  (GPIOC_BASE + 12)   /* 0x4001100C */
#define GPIOD_ODR_Addr  (GPIOD_BASE + 12)   /* 0x4001140C */
#define GPIOE_ODR_Addr  (GPIOE_BASE + 12)   /* 0x4001180C */

/* GPIO 输入数据寄存器（IDR）地址 */
#define GPIOA_IDR_Addr  (GPIOA_BASE + 8)    /* 0x40010808 */
#define GPIOB_IDR_Addr  (GPIOB_BASE + 8)    /* 0x40010C08 */
#define GPIOC_IDR_Addr  (GPIOC_BASE + 8)    /* 0x40011008 */
#define GPIOD_IDR_Addr  (GPIOD_BASE + 8)    /* 0x40011408 */
#define GPIOE_IDR_Addr  (GPIOE_BASE + 8)    /* 0x40011808 */

/* 端口输出：PAout(0) = 1;  PAout(0) = 0; */
#define PAout(n)  BIT_ADDR(GPIOA_ODR_Addr, n)
#define PBout(n)  BIT_ADDR(GPIOB_ODR_Addr, n)
#define PCout(n)  BIT_ADDR(GPIOC_ODR_Addr, n)
#define PDout(n)  BIT_ADDR(GPIOD_ODR_Addr, n)
#define PEout(n)  BIT_ADDR(GPIOE_ODR_Addr, n)

/* 端口输入：if (PAin(1)) { ... } */
#define PAin(n)   BIT_ADDR(GPIOA_IDR_Addr, n)
#define PBin(n)   BIT_ADDR(GPIOB_IDR_Addr, n)
#define PCin(n)   BIT_ADDR(GPIOC_IDR_Addr, n)
#define PDin(n)   BIT_ADDR(GPIOD_IDR_Addr, n)
#define PEin(n)   BIT_ADDR(GPIOE_IDR_Addr, n)

#endif
