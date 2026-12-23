/**
 * bsp_buzzer.c - 有源蜂鸣器 PA15
 * 触发电平由 app_config.h 的 BUZZER_ACTIVE_HIGH 决定：
 * 1 = 高电平响（默认）；0 = 低电平响的驱动模块（蜂鸣器一直响就改这个）
 */
#include "bsp_buzzer.h"
#include "app_config.h"

#define BUZZ_PORT  GPIOA
#define BUZZ_PIN   GPIO_PIN_15

#if BUZZER_ACTIVE_HIGH
#define BUZZ_ON_LEVEL   GPIO_PIN_SET
#define BUZZ_OFF_LEVEL  GPIO_PIN_RESET
#else
#define BUZZ_ON_LEVEL   GPIO_PIN_RESET
#define BUZZ_OFF_LEVEL  GPIO_PIN_SET
#endif

static uint8_t  s_active = 0;
static uint8_t  s_phase  = 0;      /* 1=响阶段 0=停阶段 */
static uint8_t  s_repeat = 0;
static uint16_t s_on_ms  = 0;
static uint16_t s_off_ms = 0;
static uint32_t s_t0     = 0;

void Buzzer_Init(void)
{
    Buzzer_Off();
}

void Buzzer_On(void)
{
    HAL_GPIO_WritePin(BUZZ_PORT, BUZZ_PIN, BUZZ_ON_LEVEL);
}

void Buzzer_Off(void)
{
    HAL_GPIO_WritePin(BUZZ_PORT, BUZZ_PIN, BUZZ_OFF_LEVEL);
}

void Buzzer_Beep(uint16_t on_ms, uint16_t off_ms, uint8_t repeat)
{
    if (repeat == 0) {
        return;
    }
    s_on_ms  = on_ms;
    s_off_ms = off_ms;
    s_repeat = repeat;
    s_phase  = 1;
    s_active = 1;
    s_t0     = HAL_GetTick();
    Buzzer_On();
}

void Buzzer_Poll(void)
{
    uint32_t now;
    if (s_active == 0) {
        return;
    }
    now = HAL_GetTick();
    if (s_phase != 0) {
        if (now - s_t0 >= s_on_ms) {
            Buzzer_Off();
            s_phase = 0;
            s_t0 = now;
        }
    } else {
        if (now - s_t0 >= s_off_ms) {
            s_repeat--;
            if (s_repeat == 0) {
                s_active = 0;
                return;
            }
            Buzzer_On();
            s_phase = 1;
            s_t0 = now;
        }
    }
}

uint8_t Buzzer_IsBusy(void)
{
    return s_active;
}
