/**
 * bsp_led.c - 状态灯 PC13（低电平亮）
 */
#include "bsp_led.h"

#define LED_PORT  GPIOC
#define LED_PIN   GPIO_PIN_13

static uint16_t s_blink_ms = 0;
static uint32_t s_last = 0;

void LED_Init(void)
{
    LED_Off();
}

void LED_On(void)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);   /* 低电平亮 */
}

void LED_Off(void)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
}

void LED_Toggle(void)
{
    HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
}

void LED_SetBlink(uint16_t period_ms)
{
    s_blink_ms = period_ms;
    s_last = HAL_GetTick();
    if (period_ms == 0) {
        LED_Off();
    }
}

void LED_Poll(void)
{
    uint32_t now;
    if (s_blink_ms == 0) {
        return;
    }
    now = HAL_GetTick();
    if (now - s_last >= (uint32_t)(s_blink_ms / 2U)) {
        s_last = now;
        LED_Toggle();
    }
}
