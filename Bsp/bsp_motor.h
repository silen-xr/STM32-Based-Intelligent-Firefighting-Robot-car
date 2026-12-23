/**
 * bsp_motor.h - TB6612 双路电机驱动
 * 左电机: TIM3_CH1(PA6)=PWM_A, PB12=AIN1, PB13=AIN2
 * 右电机: TIM3_CH2(PA7)=PWM_B, PB14=BIN1, PB15=BIN2
 * 20kHz, PSC=0, ARR=3599 -> 占空比范围 0~3599
 */
#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include "stm32f1xx_hal.h"

void Motor_Init(void);                        /* 启动 PWM，上电输出 0 */
void Motor_Set(int16_t left, int16_t right);  /* -3599~+3599，符号=方向，0=滑行 */
void Motor_Brake(void);                       /* 双路 IN1=IN2=1 短路刹车 */
void Motor_Coast(void);                       /* 双路 IN1=IN2=0 滑行 */

#endif /* BSP_MOTOR_H */
