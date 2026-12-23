/**
 * bsp_delay.c - DWT 微秒延时
 * 依赖：无（仅 CMSIS DWT）
 */
#include "bsp_delay.h"

void Delay_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);   /* 72MHz -> 72 ticks/us */
    while ((DWT->CYCCNT - start) < ticks) {
        /* 忙等 */
    }
}

uint32_t Micros(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}
