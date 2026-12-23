/**
 * bsp_servo.h - 50Hz 舵机 x2（TIM1_CH1=PA8 / TIM1_CH4=PA11）
 * CCR 直写微秒(500~2500)，每路独立零点 offset 叠加；
 * 分时保护：每拍最多驱动一路（红线：SERVO1/SERVO2 禁止同时大幅转动）。
 */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include "stm32f1xx_hal.h"

#define SERVO_CH1  0U      /* PA8  扫风 */
#define SERVO_CH2  1U      /* PA11 分拣/投球 */

void     Servo_Init(void);                        /* 启动 PWM 并回中 1500+offset */
void     Servo_SetUS(uint8_t ch, uint16_t us);    /* 目标微秒(逻辑值，钳位500~2500) */
uint16_t Servo_GetUS(uint8_t ch);                 /* 当前实际微秒 */
void     Servo_SweepStart(uint8_t ch, uint16_t center_us, uint16_t ampl_us, uint16_t half_ms);
void     Servo_SweepStop(uint8_t ch);             /* 停扫并回中位 */
void     Servo_Poll20ms(void);                    /* 20ms 调用：斜率限速 + 双路分时 */

#endif /* BSP_SERVO_H */
