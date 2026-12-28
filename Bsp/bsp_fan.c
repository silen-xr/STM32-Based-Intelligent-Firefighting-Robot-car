/**
 * bsp_fan.c - 灭火风机开关 PA5（高电平开）
 */
#include "bsp_fan.h"
#include "app_config.h"

#define FAN_PORT  GPIOA
#define FAN_PIN   GPIO_PIN_5

void Fan_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET);   /* 先拉低再切输出，防上电自转 */
    gpio.Pin = FAN_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(FAN_PORT, &gpio);
    Fan_Off();      /* 配置后再次确保关闭 */
}

void Fan_On(void)
{
#if FAN_ENABLE
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_SET);
#else
    /* 风机禁用：保持 PA5 低电平，避免误驱动 */
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET);
#endif
}

void Fan_Off(void)
{
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET);
}

uint8_t Fan_IsOn(void)
{
#if FAN_ENABLE
    return (HAL_GPIO_ReadPin(FAN_PORT, FAN_PIN) == GPIO_PIN_SET) ? 1U : 0U;
#else
    return 0U;
#endif
}
