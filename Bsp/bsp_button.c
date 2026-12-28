/**
 * bsp_button.c - 启动按钮 PA12
 */
#include "bsp_button.h"
#include "app_config.h"

#define KEY_PORT  GPIOA
#define KEY_PIN   GPIO_PIN_12

static uint8_t    s_stable = 0;       /* 去抖后电平，1=按下 */
static uint8_t    s_raw_last = 0;
static uint8_t    s_long_fired = 0;
static uint8_t    s_armed = 0;        
static uint32_t   s_last_change = 0;
static uint32_t   s_press_t0 = 0;
static BtnEvent_t s_evt = BTN_EVT_NONE;

void Button_Init(void)
{
    s_stable = 0;
    s_raw_last = 0;
    s_long_fired = 0;
    s_armed = 0;
    s_evt = BTN_EVT_NONE;
    s_last_change = HAL_GetTick();
}

void Button_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = (HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN) == GPIO_PIN_RESET) ? 1U : 0U;

    if (raw != s_raw_last) {
        s_raw_last = raw;
        s_last_change = now;                 
    }

    if ((raw != s_stable) && (now - s_last_change >= BTN_DEBOUNCE_MS)) {
        s_stable = raw;                      
        if (s_stable != 0) {
            s_press_t0 = now;
            s_long_fired = 0;
        } else {
            s_armed = 1;                     
            if ((s_armed != 0) && (s_long_fired == 0) && (now - s_press_t0 < BTN_LONG_MS)) {
                s_evt = BTN_EVT_SHORT;      
            }
        }
    }

    if ((s_armed == 0U) && (s_stable == 0U) && (raw == 0U) &&
        (now - s_last_change >= BTN_DEBOUNCE_MS)) {
        s_armed = 1U;                        
    }

    if ((s_armed != 0) && (s_stable != 0) && (s_long_fired == 0) && (now - s_press_t0 >= BTN_LONG_MS)) {
        s_long_fired = 1;
        s_evt = BTN_EVT_LONG;                
    }
}

BtnEvent_t Button_GetEvent(void)
{
    BtnEvent_t e = s_evt;
    s_evt = BTN_EVT_NONE;
    return e;
}

uint8_t Button_IsPressed(void)
{
    return s_stable;
}
