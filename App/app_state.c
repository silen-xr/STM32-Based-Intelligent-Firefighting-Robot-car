/**
 * app_state.c - 车辆状态机（模块2：完整灭火闭环，对准用车体旋转，不含舵机）
 *
 * IDLE       待机等按键：仅火焰检测（默认不报警），电机/风机强制关闭
 * RUN        五路循迹 + 超声波避障；发现火或 20s -> SEARCH
 * SEARCH     原地慢转找火；找到 -> ALIGN；15s 未找到 -> DONE
 * ALIGN      按火焰方向原地微调 + 慢速接近；正中且 <28cm -> EXTINGUISH；5s 超时直接吹
 * EXTINGUISH 停车吹风 3s -> 复检 0.5s；复燃回 ALIGN 重吹(≤3 次)；灭了 -> DONE
 * DONE       停车、风机停、LED 快闪、长鸣 1s（只在进入时响一次）
 * FAULT      低电等保护，停机
 */
#include "app_state.h"
#include "app_config.h"
#include "app_line.h"
#include "app_route.h"
#include "app_chassis.h"
#include "app_fire.h"
#include "app_turret.h"
#include "bsp_button.h"
#include "bsp_led.h"
#include "bsp_buzzer.h"
#include "bsp_fan.h"
#include "app_debug.h"
#include "stm32f1xx_hal.h"

static CarState_t   s_state = ST_IDLE;
static const char  *s_fault_reason = "";
static uint32_t     s_state_t0 = 0;
static uint8_t      s_ext_phase = 0;    /* 0=吹风中 1=复检中 */
static uint8_t      s_ext_count = 0;    /* 已吹风次数 */

/* ---------- 状态入口动作 ---------- */
static void EnterState(CarState_t s)
{
    s_state = s;
    s_state_t0 = HAL_GetTick();
    Debug_Printf("[ST] -> %s\r\n", State_Name(s));   /* 状态跳转打串口，方便定位误触发 */

    switch (s) {
    case ST_IDLE:
        LED_SetBlink(500);              /* 慢闪 */
        Chassis_Stop();                 /* 待机绝不进入工作状态：电机/风机强制关 */
        Fan_Off();
        Fire_SetAlarmEnable(FIRE_ALARM_IN_IDLE);  /* 待机默认只检测不报警 */
        break;

    case ST_RUN:
        LED_SetBlink(0);
        LED_Off();
        Fire_SetAlarmEnable(1);         /* 按键启动后恢复正常报警（仅火焰点位响，共 4 次） */
#if SELFTEST_MODE
        Line_Start();
#else
        Route_Start();                  /* 正式比赛：按航点表 W0→W16 执行（new.md §4） */
#endif
        Fire_Reset();
        s_ext_count = 0;
        break;

    case ST_SEARCH:
        LED_SetBlink(0);
        LED_On();
        break;

    case ST_ALIGN:
        break;

    case ST_EXTINGUISH:
        s_ext_phase = 0;
        s_ext_count++;
        Chassis_Stop();                 /* 先停电机再开风机，严禁大功率设备同时工作 */
        Fan_On();                       /* 全开吹风（app_chassis 内还有互锁双保险） */
        break;

    case ST_DONE:
        Fan_Off();
        Chassis_Stop();
        LED_SetBlink(150);              /* 快闪 */
        Fire_PointDone();               /* 灭完点位，重新武装 */
        break;

    case ST_FAULT:
        Debug_Printf("[ST] FAULT reason=%s\r\n", s_fault_reason);
        Fan_Off();
        Line_Stop();
        Turret_Abort();                 /* 故障停机：出球舵机立即收回，转盘慢回中位 */
        LED_SetBlink(150);
        break;

    default:
        break;
    }
}

void State_Init(void)
{
    s_fault_reason = "";
    s_ext_phase = 0;
    s_ext_count = 0;
    EnterState(ST_IDLE);
}

void State_AutoStart(void)
{
#if AUTO_START
    if (s_state == ST_IDLE) {
        EnterState(ST_RUN);             /* 上电自检结束直接发车，无需按键 */
    }
#endif
}

CarState_t State_Get(void)
{
    return s_state;
}

const char *State_Name(CarState_t s)
{
    switch (s) {
    case ST_IDLE:       return "IDLE";
    case ST_RUN:        return "RUN";
    case ST_SEARCH:     return "SRCH";
    case ST_ALIGN:      return "ALGN";
    case ST_EXTINGUISH: return "EXTG";
    case ST_DONE:       return "DONE";
    case ST_FAULT:      return "FLT";
    default:            return "?";
    }
}

void Fault_Enter(const char *reason)
{
    s_fault_reason = reason;
    EnterState(ST_FAULT);
}

const char *Fault_GetReason(void)
{
    return s_fault_reason;
}

void State_Update20ms(void)
{
    BtnEvent_t evt = Button_GetEvent();
    uint32_t now = HAL_GetTick();

    switch (s_state) {

    /* ---------------- 待机：仅火焰检测，无任何工作动作 ---------------- */
    case ST_IDLE:
        Chassis_Stop();                 /* 双保险：待机期间输出保持关闭 */
        Fan_Off();
#if SELFTEST_MODE
        if (evt == BTN_EVT_SHORT || evt == BTN_EVT_LONG) {
            EnterState(ST_RUN);
        }
#else
        if (evt == BTN_EVT_LONG) {      /* 正式比赛：长按 500ms 防误触启动 */
            EnterState(ST_RUN);
        }
#endif
        break;

    /* ---------------- 循迹 + 避障 / 比赛航线 ---------------- */
    case ST_RUN:
#if SELFTEST_MODE
        Line_Update20ms();
#else
        Route_Update20ms();
        if (Route_IsDone()) {
            EnterState(ST_DONE);
            break;
        }
#endif
#if BTN_STOP_IN_RUN
        if (evt == BTN_EVT_SHORT) {
#if SELFTEST_MODE
            Line_Stop();
#else
            Route_Abort();
#endif
            EnterState(ST_IDLE);
            break;
        }
#endif
#if SELFTEST_MODE
        if (Fire_IsFire() || (now - s_state_t0 >= RUN_TIMEOUT_MS)) {
            Line_Stop();
            EnterState(ST_SEARCH);
        }
#endif
        break;

    /* ---------------- 原地找火 ---------------- */
    case ST_SEARCH:
        Chassis_SetVelocity(0.0f, SEARCH_W_DEGPS);
        if (Fire_IsFire()) {
            EnterState(ST_ALIGN);
        } else if (now - s_state_t0 >= SEARCH_TIMEOUT_MS) {
            EnterState(ST_DONE);        /* 找不到，放弃保底停车 */
        }
        break;

    /* ---------------- 对准火源（车体旋转，无舵机） ---------------- */
    case ST_ALIGN: {
        int8_t dir = Fire_GetDirection();
        float  d = Line_GetSonarCM();

        if (d > 0.5f && d < ALIGN_STOP_CM) {
            /* 已进入灭火距离 */
            if (dir == 0) {
                EnterState(ST_EXTINGUISH);
                break;
            }
            Chassis_SetVelocity(0.0f, (float)dir * ALIGN_W_DEGPS);  /* 近距原地精调 */
        } else if (dir == 0) {
            Chassis_SetVelocity(ALIGN_V_MMPS, 0.0f);                /* 正中 -> 慢速接近 */
        } else {
            Chassis_SetVelocity(0.0f, (float)dir * ALIGN_W_DEGPS);  /* 先转向火源 */
        }

        if (now - s_state_t0 >= ALIGN_TIMEOUT_MS) {
            EnterState(ST_EXTINGUISH);  /* 5s 超时直接吹 */
        }
        break;
    }

    /* ---------------- 吹风灭火 + 复检 ---------------- */
    case ST_EXTINGUISH:
        if (s_ext_phase == 0) {
            if (now - s_state_t0 >= EXTINGUISH_BLOW_MS) {
                Fan_Off();
                s_ext_phase = 1;
                s_state_t0 = now;
            }
        } else {
            if (now - s_state_t0 >= EXTINGUISH_RECHECK_MS) {
                if (Fire_IsFire() && s_ext_count < EXTINGUISH_RETRY_MAX) {
                    EnterState(ST_ALIGN);   /* 复燃：回去重新对准再吹 */
                } else {
                    EnterState(ST_DONE);
                }
            }
        }
        break;

    /* ---------------- 完成 ---------------- */
    case ST_DONE:
        /* 保持停车 */
        break;

    case ST_FAULT:
        Line_Stop();
        break;

    default:
        EnterState(ST_IDLE);
        break;
    }
}
