/**
 * bsp_encoder.h - MG513 霍尔编码器（TIM2=左 PA0/PA1, TIM4=右 PB6/PB7）
 * 编码器模式 4 倍频，1560 counts/轮转
 */
#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "stm32f1xx_hal.h"

void    Encoder_Init(void);
int16_t Encoder_ReadDeltaL(void);   /* 读取并清零，单位 counts（带方向符号） */
int16_t Encoder_ReadDeltaR(void);
float   Encoder_CountsToMM(int16_t counts);
float   Encoder_CountsToMmps(int16_t counts);  /* counts/20ms -> mm/s */

#endif /* BSP_ENCODER_H */
