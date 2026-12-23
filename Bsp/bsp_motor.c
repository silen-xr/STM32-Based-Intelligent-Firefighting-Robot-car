/**
 * bsp_motor.c - TB6612 双路电机驱动
 * 真值表: IN1=1,IN2=0 正转 | 0,1 反转 | 0,0 滑行 | 1,1 刹车
 * 改占空比只写 CCR，不动 ARR（改 ARR 会变频率、电机啸叫）
 */
#include "bsp_motor.h"
#include "tim.h"
#include "app_config.h"

/* 左电机 */
#define AIN1_PORT  GPIOB
#define AIN1_PIN   GPIO_PIN_12
#define AIN2_PORT  GPIOB
#define AIN2_PIN   GPIO_PIN_13
/* 右电机 */
#define BIN1_PORT  GPIOB
#define BIN1_PIN   GPIO_PIN_14
#define BIN2_PORT  GPIOB
#define BIN2_PIN   GPIO_PIN_15

static int16_t ClampPwm(int16_t v)
{
    if (v > PWM_MAX) {
        v = PWM_MAX;
    }
    if (v < -PWM_MAX) {
        v = -PWM_MAX;
    }
    return v;
}

/* 单路输出：v>0 正转，v<0 反转，v==0 滑行 */
static void Motor_SetOne(uint32_t ch, GPIO_TypeDef *p1, uint16_t n1,
                         GPIO_TypeDef *p2, uint16_t n2, int16_t v)
{
    v = ClampPwm(v);
    if (v > 0) {
        HAL_GPIO_WritePin(p1, n1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(p2, n2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, ch, (uint32_t)v);
    } else if (v < 0) {
        HAL_GPIO_WritePin(p1, n1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(p2, n2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, ch, (uint32_t)(-v));
    } else {
        HAL_GPIO_WritePin(p1, n1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(p2, n2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, ch, 0);
    }
}

void Motor_Init(void)
{
    Motor_Coast();
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
}

void Motor_Set(int16_t left, int16_t right)
{
#if MOTOR_L_INV
    left = (int16_t)(-left);
#endif
#if MOTOR_R_INV
    right = (int16_t)(-right);
#endif
    Motor_SetOne(TIM_CHANNEL_1, AIN1_PORT, AIN1_PIN, AIN2_PORT, AIN2_PIN, left);
    Motor_SetOne(TIM_CHANNEL_2, BIN1_PORT, BIN1_PIN, BIN2_PORT, BIN2_PIN, right);
}

void Motor_Brake(void)
{
    HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN1_PORT, BIN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN2_PORT, BIN2_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
}

void Motor_Coast(void)
{
    HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN1_PORT, BIN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_PORT, BIN2_PIN, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
}
