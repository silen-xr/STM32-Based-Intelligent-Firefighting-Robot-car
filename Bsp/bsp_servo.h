/**
 * bsp_servo.h - 50Hz 舵机 x2（TIM1_CH1=PA8 转盘 / TIM1_CH4=PA11 出球）
 * CCR 直写微秒(500~2500)，每路独立零点 offset 叠加；
 * 转盘走斜率限速，出球击打走 Servo_JumpTo 快速直写；
 * 分时保护：Servo_Poll20ms 每拍最多驱动一路，避免两路同时大幅转动。
 */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include "stm32f1xx_hal.h"

#define SERVO_CH1  0U      /* PA8  TIM1_CH1 转盘转球舵机 */
#define SERVO_CH2  1U      /* PA11 TIM1_CH4 出球击打舵机 */

void     Servo_Init(void);                        /* 启动 TIM1 两路 PWM 并回中 1500+offset */
void     Servo_SetUS(uint8_t ch, uint16_t us);    /* 设目标(逻辑值，钳位500~2500)，按 SERVO_SLEW_US 慢转 */
void     Servo_JumpTo(uint8_t ch, uint16_t us);   /* 立即直写目标(不受斜率限制)，用于出球击打/回位 */
uint16_t Servo_GetUS(uint8_t ch);                 /* 当前实际微秒(逻辑值) */
uint16_t Servo_GetTargetUS(uint8_t ch);           /* 当前目标微秒(逻辑值，已钳位) */
void     Servo_Poll20ms(void);                    /* 20ms 调用：斜率限速 + 两路分时 */

#endif /* BSP_SERVO_H */
