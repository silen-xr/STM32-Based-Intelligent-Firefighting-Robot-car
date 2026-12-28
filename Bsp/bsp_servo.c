/**
 * bsp_servo.c - 50Hz 舵机 x2 驱动
 * TIM1: PSC=71, ARR=19999 -> 1MHz 计数，CCR 单位即微秒(500~2500)。
 * CH1=PA8 转盘舵机；CH4=PA11 出球舵机。
 * 每路目标值 + 独立 offset；Servo_Poll20ms 每拍最多动一路、每拍最多
 * SERVO_SLEW_US 微秒，保证两路不会同时大幅转动（防 5V 轨电流拉爆）。
 * 出球击打需要瞬时动作，调用 Servo_JumpTo 直接改 CCR。
 */
#include "bsp_servo.h"
#include "app_config.h"
#include "tim.h"

#define US_MIN  500U
#define US_MAX  2500U

typedef struct {
    uint16_t cur_us;        /* 当前实际微秒（不含 offset） */
    uint16_t tgt_us;        /* 目标微秒（不含 offset） */
} Servo_t;

static Servo_t s_sv[2];

static uint16_t ClampUS(uint16_t us)
{
    if (us < US_MIN) { return US_MIN; }
    if (us > US_MAX) { return US_MAX; }
    return us;
}

#if TURRET_ENABLE
static void WriteCCR(uint8_t ch, uint16_t us)
{
    uint16_t out = (uint16_t)(us + ((ch == SERVO_CH1) ? SERVO1_OFFSET_US
                                                      : SERVO2_OFFSET_US));
    out = ClampUS(out);
    if (ch == SERVO_CH1) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, out);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, out);
    }
}
#endif

void Servo_Init(void)
{
    uint16_t ch1_init = ClampUS((uint16_t)TURRET_HOME_US);   /* 转盘初始位置 */
    uint16_t ch2_init = ClampUS((uint16_t)THROW_REST_US);     /* 出球舵机回收位 */

    s_sv[SERVO_CH1].cur_us = ch1_init;
    s_sv[SERVO_CH1].tgt_us = ch1_init;
    s_sv[SERVO_CH2].cur_us = ch2_init;
    s_sv[SERVO_CH2].tgt_us = ch2_init;

#if TURRET_ENABLE
    /* 先把两路 CCR 写成各自的初始位置，再开 PWM，避免上电先跳到 1500 再回位 */
    WriteCCR(SERVO_CH1, ch1_init);
    WriteCCR(SERVO_CH2, ch2_init);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
#else
    __HAL_TIM_MOE_DISABLE(&htim1);  /* 暂不启用舵机：不启动 PWM，PA8/PA11 无脉冲输出 */
    __HAL_TIM_DISABLE(&htim1);
#endif
}

void Servo_SetUS(uint8_t ch, uint16_t us)
{
    uint16_t v;

    if (ch > SERVO_CH2) { return; }
    v = ClampUS(us);
    s_sv[ch].tgt_us = v;
#if !TURRET_ENABLE
    s_sv[ch].cur_us = v;            /* 禁用时软件位置直接到位，避免航线等待舵机超时 */
#endif
}

void Servo_JumpTo(uint8_t ch, uint16_t us)
{
    if (ch > SERVO_CH2) { return; }
    s_sv[ch].tgt_us = ClampUS(us);
    s_sv[ch].cur_us = s_sv[ch].tgt_us;
#if TURRET_ENABLE
    WriteCCR(ch, s_sv[ch].cur_us);
#endif
}

uint16_t Servo_GetUS(uint8_t ch)
{
    return (ch <= SERVO_CH2) ? s_sv[ch].cur_us : 0U;
}

uint16_t Servo_GetTargetUS(uint8_t ch)
{
    return (ch <= SERVO_CH2) ? s_sv[ch].tgt_us : 0U;
}

void Servo_Poll20ms(void)
{
#if !TURRET_ENABLE
    return;
#else
    uint8_t pick = 0xFFU;

    /* 分时移动：每拍只动一路（SERVO2 优先，SERVO1 让一拍） */
    if (s_sv[SERVO_CH2].cur_us != s_sv[SERVO_CH2].tgt_us) {
        pick = SERVO_CH2;
    } else if (s_sv[SERVO_CH1].cur_us != s_sv[SERVO_CH1].tgt_us) {
        pick = SERVO_CH1;
    }
    if (pick == 0xFFU) {
        return;
    }

    {
        uint16_t cur = s_sv[pick].cur_us;
        uint16_t tgt = s_sv[pick].tgt_us;
        uint16_t step = (SERVO_SLEW_US < 1) ? 1U : (uint16_t)SERVO_SLEW_US;
        if (cur < tgt) {
            cur = (uint16_t)((tgt - cur > step) ? cur + step : tgt);
        } else {
            cur = (uint16_t)((cur - tgt > step) ? cur - step : tgt);
        }
        s_sv[pick].cur_us = cur;
        WriteCCR(pick, cur);
    }
#endif
}
