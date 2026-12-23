/**
 * bsp_vbat.h - 电池电压采样（PA4 = ADC1_IN4，10k/3.3k 分压）
 */
#ifndef BSP_VBAT_H
#define BSP_VBAT_H

#include "stm32f1xx_hal.h"

void     Vbat_Init(void);          /* 含 ADC 上电校准，必须先调用 */
uint16_t Vbat_GetRaw(void);        /* 0~4095 */
float    Vbat_GetVoltage(void);    /* 电池实际电压 */

#endif /* BSP_VBAT_H */
