/**
 * bsp_servo.c - 50Hz 舵机 x2 驱动
 * TIM1: PSC=71, ARR=19999 -> 1MHz 计数，CCR 单位即微秒(500~2500)。
 * 每路目标值 + 独立 offset；Servo_Poll20ms 每拍最多动一路、每拍最多
 * SERVO_SLEW_US 微秒，保证两路不会同时大幅转动（防 5V 轨电流拉爆）。
 */
#include "bsp_servo.h"
#include "app_config.h"
#include "tim.h"

#define US_MIN  500U
#define US_MAX  2500U

typedef struct {
    uint16_t cur_us;        /* 当前实际微秒（不含 offset） */
    uint16_t tgt_us;        /* 目标微秒 */
    uint16_t sweep_center;  /* 扫描中位 */
    uint16_t sweep_ampl;    /* 扫描半幅 */
    uint16_t sweep_half_ms; /* 单程时长 */
    uint8_t  sweeping;
    uint8_t  sweep_pos;     /* 0=当前往低处 1=往高处 */
    uint32_t sweep_t0;
} Servo_t;

static Servo_t s_sv[2];

static uint16_t ClampUS(uint16_t us)
{
    if (us < US_MIN) { return US_MIN; }
    if (us > US_MAX) { return US_MAX; }
    return us;
}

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

void Servo_Init(void)
{
    s_sv[0].cur_us = 1500;
    s_sv[0].tgt_us = 1500;
    s_sv[1].cur_us = 1500;
    s_sv[1].tgt_us = 1500;
    s_sv[0].sweeping = 0;
    s_sv[1].sweeping = 0;

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    WriteCCR(SERVO_CH1, 1500);      /* 上电回中 */
    WriteCCR(SERVO_CH2, 1500);
}

void Servo_SetUS(uint8_t ch, uint16_t us)
{
    if (ch > SERVO_CH2) { return; }
    s_sv[ch].sweeping = 0;
    s_sv[ch].tgt_us = ClampUS(us);
}

uint16_t Servo_GetUS(uint8_t ch)
{
    return (ch <= SERVO_CH2) ? s_sv[ch].cur_us : 0U;
}

void Servo_SweepStart(uint8_t ch, uint16_t center_us, uint16_t ampl_us, uint16_t half_ms)
{
    if (ch > SERVO_CH2) { return; }
    s_sv[ch].sweep_center = ClampUS(center_us);
    s_sv[ch].sweep_ampl   = ampl_us;
    s_sv[ch].sweep_half_ms = (half_ms < 100U) ? 100U : half_ms;
    s_sv[ch].sweep_pos    = 0;
    s_sv[ch].sweep_t0     = HAL_GetTick();
    s_sv[ch].sweeping     = 1;
    s_sv[ch].tgt_us       = ClampUS((uint16_t)(s_sv[ch].sweep_center - s_sv[ch].sweep_ampl));
}

void Servo_SweepStop(uint8_t ch)
{
    if (ch > SERVO_CH2) { return; }
    s_sv[ch].sweeping = 0;
    s_sv[ch].tgt_us   = s_sv[ch].sweep_center;   /* 停扫回中 */
}

void Servo_Poll20ms(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  ch, pick = 0xFFU;

    /* 1. 扫描目标更新（只改目标值，不动硬件） */
    for (ch = 0; ch < 2; ch++) {
        if (s_sv[ch].sweeping && (now - s_sv[ch].sweep_t0 >= s_sv[ch].sweep_half_ms)) {
            s_sv[ch].sweep_t0 = now;
            s_sv[ch].sweep_pos ^= 1U;
            if (s_sv[ch].sweep_pos) {
                s_sv[ch].tgt_us = ClampUS((uint16_t)(s_sv[ch].sweep_center + s_sv[ch].sweep_ampl));
            } else {
                s_sv[ch].tgt_us = ClampUS((uint16_t)(s_sv[ch].sweep_center - s_sv[ch].sweep_ampl));
            }
        }
    }

    /* 2. 分时移动：每拍只动一路（SERVO2 动作优先，扫风让一拍） */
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
        if (cur < tgt) {
            cur = (uint16_t)((tgt - cur > SERVO_SLEW_US) ? cur + SERVO_SLEW_US : tgt);
        } else {
            cur = (uint16_t)((cur - tgt > SERVO_SLEW_US) ? cur - SERVO_SLEW_US : tgt);
        }
        s_sv[pick].cur_us = cur;
        WriteCCR(pick, cur);
    }
}
