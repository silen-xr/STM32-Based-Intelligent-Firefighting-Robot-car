/**
 * bsp_fan.c - 灭火风机开关 PA5（高电平开）
 */
#include "bsp_fan.h"

#define FAN_PORT  GPIOA
#define FAN_PIN   GPIO_PIN_5

void Fan_Init(void)
{
    Fan_Off();      /* 上电第一时间拉低，防栅极浮空风机自转 */
}

void Fan_On(void)
{
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_SET);
}

void Fan_Off(void)
{
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET);
}

uint8_t Fan_IsOn(void)
{
    return (HAL_GPIO_ReadPin(FAN_PORT, FAN_PIN) == GPIO_PIN_SET) ? 1U : 0U;
}
