/**
 * app_chassis.c - 差速底盘 + 20ms 速度环
 * 每拍：读两侧编码器增量 -> 增量式 PI -> Motor_Set
 * 里程计 s_odom 累计编码器计数，供避障分段用
 */
#include "app_chassis.h"
#include "app_config.h"
#include "app_pid.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_fan.h"
#include "stm32f1xx_hal.h"

#define TRACK_HALF_MM  (WHEEL_TRACK_MM / 2.0f)

static PI_Inc_t s_piL, s_piR;
static int16_t  s_tgtL = 0, s_tgtR = 0;
static int16_t  s_spdL = 0, s_spdR = 0;
static int32_t  s_odomL = 0, s_odomR = 0;
static int32_t  s_outL = 0, s_outR = 0;    /* 当前实际输出（斜率限制用） */
static uint8_t  s_hold_brake = 0;
static uint32_t s_last_t = 0;              /* 上一拍时刻，测速窗口归一化用 */
static int16_t  s_fltL = 0, s_fltR = 0;    /* 上拍有效反馈，丢计数防御用 */
static uint8_t  s_fltHoldL = 0, s_fltHoldR = 0;  /* 丢计数防御只保持一拍，避免永久锁死 */

static int16_t Abs16(int16_t v)
{
    return (v < 0) ? (int16_t)-v : v;
}

void Chassis_Init(void)
{
    Motor_Init();
    Encoder_Init();
    PI_IncInit(&s_piL, PI_KP, PI_KI, PI_I_MAX, PI_OUT_MAX);
    PI_IncInit(&s_piR, PI_KP, PI_KI, PI_I_MAX, PI_OUT_MAX);
    s_tgtL = 0;
    s_tgtR = 0;
    s_hold_brake = 1;
    s_last_t = HAL_GetTick();
    s_fltL = 0;
    s_fltR = 0;
    s_fltHoldL = 0;
    s_fltHoldR = 0;
    Motor_Brake();
}

void Chassis_SetTargetCounts(int16_t left, int16_t right)
{
    s_tgtL = left;
    s_tgtR = right;
    s_hold_brake = 0;
}

void Chassis_SetVelocityLR(float v_left_mmps, float v_right_mmps)
{
    /* mm/s -> counts/20ms */
    int16_t l = (int16_t)(v_left_mmps  * COUNTS_PER_MM * CTRL_PERIOD_MS / 1000.0f);
    int16_t r = (int16_t)(v_right_mmps * COUNTS_PER_MM * CTRL_PERIOD_MS / 1000.0f);
    Chassis_SetTargetCounts(l, r);
}

void Chassis_SetVelocity(float v_mmps, float w_degps)
{
    /* w>0 = 右转（左轮快、右轮慢） */
    float w_radps = w_degps * 3.14159265f / 180.0f;
    float v_l = v_mmps + w_radps * TRACK_HALF_MM;
    float v_r = v_mmps - w_radps * TRACK_HALF_MM;
    Chassis_SetVelocityLR(v_l, v_r);
}

void Chassis_Stop(void)
{
    s_tgtL = 0;
    s_tgtR = 0;
    s_outL = 0;
    s_outR = 0;
    PI_IncReset(&s_piL);
    PI_IncReset(&s_piR);
    s_hold_brake = 1;
    s_last_t = HAL_GetTick();
    s_fltL = 0;
    s_fltR = 0;
    s_fltHoldL = 0;
    s_fltHoldR = 0;
    Motor_Brake();
}

/* 斜率限制：让输出每次最多变化 MOTOR_SLEW_STEP，压启动/换向浪涌 */
static int32_t SlewStep(int32_t cur, int32_t tgt)
{
    if (MOTOR_SLEW_STEP <= 0) {
        return tgt;
    }
    if (tgt > cur + MOTOR_SLEW_STEP) {
        return cur + MOTOR_SLEW_STEP;
    }
    if (tgt < cur - MOTOR_SLEW_STEP) {
        return cur - MOTOR_SLEW_STEP;
    }
    return tgt;
}

void Chassis_Update20ms(void)
{
    int16_t dl, dr;
    int32_t outL, outR;
    uint32_t now, dt;

    if (s_hold_brake != 0) {
        /* 待机/刹停状态也读编码器并累计里程计：手转车轮看 OLED 的 O: 行即可做标定
         * （手转一圈应为 ±1560）。只累计计数，不驱动电机、不喂 PI。 */
        dl = Encoder_ReadDeltaL();
        dr = Encoder_ReadDeltaR();
        s_odomL += dl;
        s_odomR += dr;
        s_spdL = 0;
        s_spdR = 0;
        Motor_Brake();
        s_outL = 0;
        s_outR = 0;
        s_last_t = HAL_GetTick();
        s_fltL = 0;
        s_fltR = 0;
        s_fltHoldL = 0;
        s_fltHoldR = 0;
        return;
    }

    dl = Encoder_ReadDeltaL();
    dr = Encoder_ReadDeltaR();
    s_odomL += dl;
    s_odomR += dr;

    /* ---- 测速窗口归一化 ----
     * 反馈是"上次调用到现在"的累计计数，隐含窗口 20ms。主循环被阻塞任务
     * （100ms 档超声、500ms 档 OLED/串口刷新）拖拍时一拍计数变成数倍，PI
     * 误判"严重超速"猛收，下一拍又误判"欠速"猛冲 -> 两轮一起突然加速。
     * 这里按实际 dt 折算回 20ms 口径；里程计仍用原始计数，不影响走位距离。 */
    now = HAL_GetTick();
    dt = now - s_last_t;
    s_last_t = now;
    if (dt < CTRL_PERIOD_MS) { dt = CTRL_PERIOD_MS; }
    if (dt > 1000U)          { dt = 1000U; }
    if (dt != CTRL_PERIOD_MS) {
        dl = (int16_t)(((int32_t)dl * (int32_t)CTRL_PERIOD_MS) / (int32_t)dt);
        dr = (int16_t)(((int32_t)dr * (int32_t)CTRL_PERIOD_MS) / (int32_t)dt);
    }

    /* ---- 单拍丢计数防御 ----
     * 编码器受电机干扰/供电瞬跌会整拍丢计数，PI 误判"严重欠速"猛给油门，
     * 左右编码器线束在一起时两轮同时中招 -> 突然加速。物理上速度一拍最多
     * 变化很小，不可能骤降到上拍 1/4 以下；遇到这种骤降沿用上拍有效值
     * （只喂 PI，里程计不受影响），下一拍恢复照常用。 */
    if (Abs16(dl) * 4 < Abs16(s_fltL) && Abs16(s_fltL) >= 10 && s_fltHoldL == 0U) {
        dl = s_fltL;
        s_fltHoldL = 1U;
    } else {
        s_fltL = dl;
        s_fltHoldL = 0U;
    }
    if (Abs16(dr) * 4 < Abs16(s_fltR) && Abs16(s_fltR) >= 10 && s_fltHoldR == 0U) {
        dr = s_fltR;
        s_fltHoldR = 1U;
    } else {
        s_fltR = dr;
        s_fltHoldR = 0U;
    }

    s_spdL = dl;
    s_spdR = dr;

    /* ---- 功率互锁：风机工作期间强制电机停转，避免大电流设备同时工作 ---- */
#if POWER_FAN_MOTOR_MUTEX
    if (Fan_IsOn()) {
        PI_IncReset(&s_piL);
        PI_IncReset(&s_piR);
        s_outL = 0;
        s_outR = 0;
        Motor_Brake();
        return;
    }
#endif

    outL = PI_IncUpdate(&s_piL, s_tgtL, dl);
    outR = PI_IncUpdate(&s_piR, s_tgtR, dr);

    /* ---- PWM 限幅：压堵转/满油门大电流 ---- */
    if (outL >  MOTOR_PWM_LIMIT) { outL =  MOTOR_PWM_LIMIT; }
    if (outL < -MOTOR_PWM_LIMIT) { outL = -MOTOR_PWM_LIMIT; }
    if (outR >  MOTOR_PWM_LIMIT) { outR =  MOTOR_PWM_LIMIT; }
    if (outR < -MOTOR_PWM_LIMIT) { outR = -MOTOR_PWM_LIMIT; }

    /* ---- 斜率限制：抑启动/换向浪涌 ---- */
    outL = SlewStep(s_outL, outL);
    outR = SlewStep(s_outR, outR);
    s_outL = outL;
    s_outR = outR;

    if (outL == 0 && outR == 0) {
        Motor_Brake();
    } else {
        Motor_Set((int16_t)outL, (int16_t)outR);
    }
}

int16_t Chassis_GetSpeedL(void) { return s_spdL; }
int16_t Chassis_GetSpeedR(void) { return s_spdR; }
int16_t Chassis_GetTargetL(void) { return s_tgtL; }
int16_t Chassis_GetTargetR(void) { return s_tgtR; }

void Chassis_ResetOdom(void)
{
    s_odomL = 0;
    s_odomR = 0;
}

void Chassis_GetOdom(int32_t *left, int32_t *right)
{
    if (left)  { *left  = s_odomL; }
    if (right) { *right = s_odomR; }
}
