/**
 * bsp_delay.h - DWT 微秒延时（超声波测距用）
 */
#ifndef BSP_DELAY_H
#define BSP_DELAY_H

#include "stm32f1xx_hal.h"

void     Delay_Init(void);      /* 使能 DWT CYCCNT，App_Init 最先调用 */
void     DelayUs(uint32_t us);  /* 忙等微秒，仅限主循环使用，禁止在中断里长延时 */
uint32_t Micros(void);          /* 自开机以来的微秒数（溢出周期约59秒） */

#endif /* BSP_DELAY_H */
