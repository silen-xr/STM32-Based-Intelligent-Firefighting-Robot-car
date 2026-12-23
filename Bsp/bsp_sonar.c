/**
 * bsp_sonar.c - HC-SR04 超声波测距
 * TRIG 拉高 ≥10us 触发，ECHO 高电平宽度 / 58 = 距离(cm)
 * 超时判定：ECHO 30ms 未回 -> 视为 >5m，返回 0
 */
#include "bsp_sonar.h"
#include "bsp_delay.h"
#include "app_config.h"

#define TRIG_PORT  GPIOB
#define TRIG_PIN   GPIO_PIN_10
#define ECHO_PORT  GPIOB
#define ECHO_PIN   GPIO_PIN_11

#define SONAR_RISE_TIMEOUT_US  15000U

void Sonar_Init(void)
{
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
}

float Sonar_GetDistanceCM(void)
{
    uint32_t t0;
    uint32_t width;

    /* 10us 触发脉冲 */
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
    DelayUs(2);
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
    DelayUs(10);
    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);

    /* 等 ECHO 上升沿 */
    t0 = Micros();
    while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_RESET) {
        if (Micros() - t0 > SONAR_RISE_TIMEOUT_US) {
            return 0.0f;
        }
    }

    /* 测量高电平宽度 */
    t0 = Micros();
    while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_SET) {
        if (Micros() - t0 > (uint32_t)SONAR_TIMEOUT_MS * 1000U) {
            return 0.0f;
        }
    }
    width = Micros() - t0;

    return (float)width / 58.0f;
}
