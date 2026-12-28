/**
 * app_fire.c - 火焰确认 + 点位级单次记录/报警
 * 启动过程（报警使能=1）：
 *   每个检测点位（Fire_PointBegin ~ Fire_PointDone）只记录一次、蜂鸣器只响一次，
 *   无论 4 路火焰传感器检测到多少次、火焰闪烁/复燃多少次，都不会再记录再响。
 * 待机测试模式（报警使能=2）：每次新确认都响（调阈值用），
 *   火焰消失超过 FIRE_CLEAR_MS 视为熄灭后重新武装。
 */
#include "app_fire.h"
#include "app_config.h"
#include "app_debug.h"
#include "bsp_flame.h"
#include "bsp_buzzer.h"
#include "stm32f1xx_hal.h"

static uint8_t  s_cnt = 0;           /* 连续检测到火焰的采样数 */
static uint8_t  s_confirmed = 0;     /* 确认有火 */
static uint8_t  s_armed = 1;         /* 单次锁存：1=可以报，0=本点位已报过 */
static uint8_t  s_win   = 0;         /* 检测点位窗口：1=处于点位检测窗口（启动过程） */
static uint8_t  s_alarm_count = 0;   /* 已报警点位数（封顶 FIRE_ALARM_MAX） */
static uint8_t  s_alarm_en = 2;      /* 报警使能：0=只检测不报警 1=正常报警 2=待机测试模式 */
static uint32_t s_clear_t0 = 0;      /* 火焰消失起始时刻 */

void Fire_Init(void)
{
    Flame_Init();
    Fire_Reset();
}

void Fire_Reset(void)
{
    s_cnt = 0;
    s_confirmed = 0;
    s_armed = 1;
    s_alarm_count = 0;
    s_clear_t0 = 0;
#if SELFTEST_MODE
    s_win = 1;                      /* 老循迹模式：整场视为一个窗口 */
#else
    s_win = 0;                      /* 航线模式：窗口只在检测点位动作期间打开 */
#endif
}

void Fire_PointBegin(void)
{
    s_cnt = 0;
    s_confirmed = 0;
    s_armed = 1;                     /* 开窗并武装：本点位首次确认才记录/报警 */
    s_clear_t0 = 0;
    s_win = 1;
}

void Fire_PointDone(void)
{
    s_cnt = 0;
    s_confirmed = 0;
    s_win = 0;                       /* 关窗：出点位后余火不再触发记录/报警 */
}

void Fire_SetAlarmEnable(uint8_t en)
{
    s_alarm_en = (en > 2U) ? 1U : en;   /* 0=静默只检测 1=正常报警 2=待机测试模式 */
}

void Fire_Poll20ms(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t mask = Flame_GetMask();

    if (mask != 0) {
        if (s_cnt < 255) {
            s_cnt++;
        }
        s_clear_t0 = now;
        if (s_cnt >= FLAME_CONFIRM_CNT && s_confirmed == 0) {
            s_confirmed = 1;
            if (s_alarm_en == 1U) {
                /* ---- 启动过程：点位窗口内只记录一次、蜂鸣器只响一次 ---- */
                if (s_win != 0 && s_armed != 0) {
                    s_armed = 0;                 /* 锁存：本点位无论再检测到多少次都不再记录/报警 */
                    Debug_Printf("[FLAME] confirmed mask=0x%02X dir=%d\r\n",
                                 mask, (int)Flame_GetDirection());
                    if (s_alarm_count < FIRE_ALARM_MAX) {
                        s_alarm_count++;
                        Buzzer_Beep(FIRE_ALARM_ON_MS, FIRE_ALARM_OFF_MS, FIRE_ALARM_BEEPS);
                        Debug_Printf("[FLAME] ALARM beep x%d (alm_cnt=%d)\r\n",
                                     FIRE_ALARM_BEEPS, (int)s_alarm_count);
                    }
                }
            } else if (s_armed != 0) {
                /* ---- 待机：0=只检测；2=测试模式每次新确认都响、不占计数 ---- */
                s_armed = 0;
                Debug_Printf("[FLAME] confirmed mask=0x%02X dir=%d\r\n",
                             mask, (int)Flame_GetDirection());
                if (s_alarm_en == 2U) {
                    Buzzer_Beep(FIRE_ALARM_ON_MS, FIRE_ALARM_OFF_MS, FIRE_ALARM_BEEPS);
                    Debug_Printf("[FLAME] TEST beep\r\n");
                }
            }
        }
    } else {
        s_cnt = 0;
        if (s_confirmed != 0 && (now - s_clear_t0) >= FIRE_CLEAR_MS) {
            s_confirmed = 0;
            if (s_alarm_en != 1U) {
                s_armed = 1;                     /* 待机/测试模式：火焰消失够久重新武装 */
            }
            /* 启动过程(1)不重新武装：由 Fire_PointBegin 开新点位窗口 */
            Debug_Printf("[FLAME] clear\r\n");
        }
    }
}

uint8_t Fire_IsFire(void)
{
    return s_confirmed;
}

int8_t Fire_GetDirection(void)
{
    return Flame_GetDirection();
}

uint8_t Fire_GetAlarmCount(void)
{
    return s_alarm_count;
}

void Fire_ForceAlarm(void)
{
    if (s_alarm_count < FIRE_ALARM_MAX) {
        s_alarm_count++;
        Buzzer_Beep(FIRE_ALARM_ON_MS, FIRE_ALARM_OFF_MS, FIRE_ALARM_BEEPS);
        Debug_Printf("[FLAME] FORCED ALARM beep x%d (alm_cnt=%d)\r\n",
                     FIRE_ALARM_BEEPS, (int)s_alarm_count);
    }
}
