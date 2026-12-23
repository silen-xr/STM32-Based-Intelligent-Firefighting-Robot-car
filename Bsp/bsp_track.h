/**
 * bsp_track.h - 5 路循迹 TCRT5000
 * TRACK1~5 = PB0/PB1/PB3/PB4/PB5（从左到右）
 */
#ifndef BSP_TRACK_H
#define BSP_TRACK_H

#include "stm32f1xx_hal.h"

void    Track_Init(void);
uint8_t Track_GetMask(void);       /* bit0~4 = TRACK1..5，1=检测到黑线 */
float   Track_GetError(void);      /* 加权偏差 -2.0~+2.0，线居中=0，正=线偏右 */
uint8_t Track_IsLineLost(void);    /* 1 = 全部脱线（error 保持上一次值） */

#endif /* BSP_TRACK_H */
