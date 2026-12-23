/**
 * bsp_flame.h - 5 路火焰传感器（数字量）
 * bit0=L1(PA2) bit1=L2(PA3) bit2=M(备用位,未接) bit3=R1(PC14) bit4=R2(PC15)
 */
#ifndef BSP_FLAME_H
#define BSP_FLAME_H

#include "stm32f1xx_hal.h"

void    Flame_Init(void);
uint8_t Flame_GetMask(void);       /* 1=检测到火焰，bit0~4 = L1,L2,M,R1,R2 */
int8_t  Flame_GetDirection(void);  /* -2强左…0正中…+2强右，无火返回 99 */

#endif /* BSP_FLAME_H */
