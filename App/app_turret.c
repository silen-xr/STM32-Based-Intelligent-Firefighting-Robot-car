/**
 * app_turret.c - 转盘转球 + 出球控制（非阻塞状态机，20ms 步进）
 *
 * 扫描流程（W3）：
 *   slot0(READ0) -> 稳定 -> 采样 N 次分类 -> slot1 -> slot2 -> 回中位
 * 投球流程（W14）：
 *   转目标孔到 THROW 位 -> 稳定 -> 出球舵机快速击打 -> 保持 -> 快速收回
 *   -> 等收回 -> 转盘回中位 -> 完成
 *
 * 所有位置/时长都在 app_config.h 的 TURRET_* / THROW_* 宏里现场标定。
 */
#include "app_turret.h"
#include "app_config.h"
#include "bsp_servo.h"
#include "bsp_color.h"
#include "bsp_fan.h"
#include "app_motion.h"
#include "app_debug.h"
#include "stm32f1xx_hal.h"

#define TURRET_US_MIN  500
#define TURRET_US_MAX  2500

/* B 区投球：按调试模式的时间间隔连续击打 4 次（回收/击打各保持 300ms） */
#define THROW_HIT_TIMES      4U
#define THROW_HIT_BEAT_MS    300U

typedef enum {
    TURRET_IDLE = 0,
    TURRET_SCAN_MOVE,
    TURRET_SCAN_SETTLE,
    TURRET_SCAN_SAMPLE,
    TURRET_SCAN_HOME,
    TURRET_THROW_MOVE,
    TURRET_THROW_SETTLE,
    TURRET_STRIKE_HOLD,
    TURRET_STRIKE_RETURN,
    TURRET_THROW_HOME
} TurretState_t;

static TurretState_t s_state = TURRET_IDLE;
static char     s_slot_color[3] = { '-', '-', '-' };
static uint8_t  s_slot = 0;
static uint8_t  s_samples = 0;
static uint8_t  s_tries = 0;
static int8_t   s_selected_slot = -1;
static int8_t   s_target_slot = -1;
static uint32_t s_sum_r = 0, s_sum_g = 0, s_sum_b = 0, s_sum_c = 0;
static uint32_t s_t0 = 0;
static uint8_t  s_strike_cnt = 0;   /* 本轮投球已击打次数 */

static uint16_t ReadPosUS(uint8_t idx)
{
    if (idx == 0U) { return (uint16_t)TURRET_READ0_US; }
    if (idx == 1U) { return (uint16_t)TURRET_READ1_US; }
    return (uint16_t)TURRET_READ2_US;
}

static uint16_t ThrowPosUS(uint8_t idx)
{
    int32_t v = (int32_t)ReadPosUS(idx) + (int32_t)TURRET_THROW_OFFSET_US;
    if (v < TURRET_US_MIN) { v = TURRET_US_MIN; }
    if (v > TURRET_US_MAX) { v = TURRET_US_MAX; }
    return (uint16_t)v;
}

static void ClearSlots(void)
{
    s_slot_color[0] = '-';
    s_slot_color[1] = '-';
    s_slot_color[2] = '-';
    s_selected_slot = -1;
    s_target_slot = -1;
}

void Turret_Init(void)
{
    ClearSlots();
    s_state = TURRET_IDLE;
    s_strike_cnt = 0;
    Servo_JumpTo(SERVO_CH1, TURRET_HOME_US);
    Servo_JumpTo(SERVO_CH2, THROW_REST_US);
    Debug_Printf("[TURRET] init home=%d rest=%d\r\n",
                 (int)TURRET_HOME_US, (int)THROW_REST_US);
}

void Turret_Reset(void)
{
    ClearSlots();
    s_state = TURRET_IDLE;
    s_strike_cnt = 0;
    Servo_JumpTo(SERVO_CH1, TURRET_HOME_US);
    Servo_JumpTo(SERVO_CH2, THROW_REST_US);
}

void Turret_Abort(void)
{
    s_state = TURRET_IDLE;
    s_selected_slot = -1;
    s_target_slot = -1;
    s_strike_cnt = 0;
    Servo_JumpTo(SERVO_CH2, THROW_REST_US);   /* 先收出球舵机，防止卡住转盘 */
    Servo_SetUS(SERVO_CH1, TURRET_HOME_US);   /* 转盘按斜率缓慢回中位 */
}

uint8_t Turret_IsBusy(void)
{
    return (s_state != TURRET_IDLE) ? 1U : 0U;
}

char Turret_GetSlotColor(uint8_t idx)
{
    return (idx < 3U) ? s_slot_color[idx] : '-';
}

void Turret_ScanStart(void)
{
    ClearSlots();
    if (Fan_IsOn() || Motion_IsActive()) {   /* 功率互斥：风机/电机工作时禁止转盘动作 */
        s_state = TURRET_IDLE;
        Debug_Printf("[TURRET] scan blocked: power busy\r\n");
        return;
    }
    s_slot = 0;
    s_samples = 0;
    s_tries = 0;
    s_sum_r = s_sum_g = s_sum_b = s_sum_c = 0;
    s_t0 = HAL_GetTick();
    Servo_SetUS(SERVO_CH1, ReadPosUS(0));
    s_state = TURRET_SCAN_MOVE;
    Debug_Printf("[TURRET] scan start\r\n");
}

int8_t Turret_SelectTarget(char target)
{
    uint8_t i;

    s_selected_slot = -1;
    if (target != 'R' && target != 'Y' && target != 'B') {
        return -1;
    }
    for (i = 0U; i < 3U; i++) {
        if (s_slot_color[i] == target) {
            s_selected_slot = (int8_t)i;
            Debug_Printf("[TURRET] target=%c -> slot%d\r\n", target, (int)i);
            return s_selected_slot;
        }
    }
    Debug_Printf("[TURRET] target=%c not in slots [%c %c %c]\r\n",
                 target, s_slot_color[0], s_slot_color[1], s_slot_color[2]);
    return -1;
}

uint8_t Turret_ThrowStart(char target)
{
    uint16_t tgt;

    if (s_state != TURRET_IDLE) {
        return 0U;
    }
    if (Fan_IsOn() || Motion_IsActive()) {   /* 功率互斥：风机/电机工作时禁止转盘/出球 */
        Debug_Printf("[TURRET] throw blocked: power busy\r\n");
        return 0U;
    }
    if (Turret_SelectTarget(target) < 0) {
        return 0U;
    }
    s_target_slot = s_selected_slot;
    s_strike_cnt = 0;
    Servo_JumpTo(SERVO_CH2, THROW_REST_US);   /* 转动前确保出球舵机在下方收回位 */
    tgt = ThrowPosUS((uint8_t)s_target_slot);
    s_t0 = HAL_GetTick();
    Servo_SetUS(SERVO_CH1, tgt);
    s_state = TURRET_THROW_MOVE;
    Debug_Printf("[TURRET] throw start slot=%d read=%d throw=%d\r\n",
                 (int)s_target_slot, (int)ReadPosUS((uint8_t)s_target_slot), (int)tgt);
    return 1U;
}

static void FinishSlotSample(uint8_t slot)
{
    uint16_t r = 0, g = 0, b = 0, c = 0;
    char col = '-';

    if (s_samples > 0U) {
        r = (uint16_t)(s_sum_r / s_samples);
        g = (uint16_t)(s_sum_g / s_samples);
        b = (uint16_t)(s_sum_b / s_samples);
        c = (uint16_t)(s_sum_c / s_samples);
        col = Color_Classify(r, g, b);
    }
    s_slot_color[slot] = col;
    Debug_Printf("[TURRET] slot%d R=%d G=%d B=%d C=%d n=%d -> %c\r\n",
                 (int)slot, (int)r, (int)g, (int)b, (int)c,
                 (int)s_samples, col);
}

/* 三球颜色各一个：已检出两种颜色、另一个孔未检出('-')时，把未检出孔补为缺的第三种颜色 */
static void InferMissingSlotColor(void)
{
    uint8_t i;
    uint8_t seen_r = 0, seen_y = 0, seen_b = 0;
    uint8_t distinct = 0;
    int8_t unknown_slot = -1;
    char missing = '-';

    for (i = 0U; i < 3U; i++) {
        char col = s_slot_color[i];
        if (col == 'R') {
            if (!seen_r) { seen_r = 1U; distinct++; }
        } else if (col == 'Y') {
            if (!seen_y) { seen_y = 1U; distinct++; }
        } else if (col == 'B') {
            if (!seen_b) { seen_b = 1U; distinct++; }
        } else {
            if (unknown_slot < 0) {
                unknown_slot = (int8_t)i;
            } else {
                unknown_slot = -2;   /* 有多个未检出孔，无法唯一推断 */
            }
        }
    }

    if ((unknown_slot >= 0) && (distinct == 2U)) {
        if (!seen_r)      { missing = 'R'; }
        else if (!seen_y) { missing = 'Y'; }
        else if (!seen_b) { missing = 'B'; }
        if (missing != '-') {
            s_slot_color[(uint8_t)unknown_slot] = missing;
            Debug_Printf("[TURRET] infer slot%d '-' -> %c\r\n",
                         (int)unknown_slot, missing);
        }
    }
}

void Turret_Update20ms(void)
{
    uint32_t now = HAL_GetTick();

    if (Fan_IsOn() || Motion_IsActive()) {   /* 功率互斥：风机/电机工作时暂停转盘状态机 */
        return;
    }

    switch (s_state) {

    case TURRET_SCAN_MOVE:
        if (Servo_GetUS(SERVO_CH1) == Servo_GetTargetUS(SERVO_CH1)) {
            s_t0 = now;
            s_state = TURRET_SCAN_SETTLE;
        }
        break;

    case TURRET_SCAN_SETTLE:
        if (now - s_t0 >= TURRET_SETTLE_MS) {
            s_sum_r = s_sum_g = s_sum_b = s_sum_c = 0;
            s_samples = 0;
            s_tries = 0;
            s_t0 = now;
            s_state = TURRET_SCAN_SAMPLE;
        }
        break;

    case TURRET_SCAN_SAMPLE: {
        uint16_t r = 0, g = 0, b = 0, c = 0;

        if (s_tries == 0U || (now - s_t0 >= TURRET_COLOR_SAMPLE_MS)) {
            s_t0 = now;
            s_tries++;
            if (Color_Read(&r, &g, &b, &c) == 0) {
                s_sum_r += r;
                s_sum_g += g;
                s_sum_b += b;
                s_sum_c += c;
                s_samples++;
            }

            if (s_samples >= TURRET_COLOR_SAMPLES ||
                s_tries >= (TURRET_COLOR_SAMPLES * 3U)) {
                FinishSlotSample(s_slot);
                if (s_slot < 2U) {
                    s_slot++;
                    s_samples = 0;
                    s_tries = 0;
                    s_sum_r = s_sum_g = s_sum_b = s_sum_c = 0;
                    Servo_SetUS(SERVO_CH1, ReadPosUS(s_slot));
                    s_state = TURRET_SCAN_MOVE;
                } else {
                    InferMissingSlotColor();
                    Servo_SetUS(SERVO_CH1, TURRET_HOME_US);
                    s_state = TURRET_SCAN_HOME;
                }
            }
        }
        break;
    }

    case TURRET_SCAN_HOME:
        if (Servo_GetUS(SERVO_CH1) == Servo_GetTargetUS(SERVO_CH1)) {
            s_state = TURRET_IDLE;
            Debug_Printf("[TURRET] scan done [%c %c %c]\r\n",
                         s_slot_color[0], s_slot_color[1], s_slot_color[2]);
        }
        break;

    case TURRET_THROW_MOVE:
        if (Servo_GetUS(SERVO_CH1) == Servo_GetTargetUS(SERVO_CH1)) {
            s_t0 = now;
            s_state = TURRET_THROW_SETTLE;
        }
        break;

    case TURRET_THROW_SETTLE:
        if (now - s_t0 >= TURRET_THROW_SETTLE_MS) {
            s_strike_cnt = 1U;
            Servo_JumpTo(SERVO_CH2, THROW_STRIKE_US);   /* 快速向上击打第 1 次 */
            s_t0 = now;
            s_state = TURRET_STRIKE_HOLD;
            Debug_Printf("[TURRET] strike %d/%d -> %dus\r\n",
                         (int)s_strike_cnt, (int)THROW_HIT_TIMES, (int)THROW_STRIKE_US);
        }
        break;

    case TURRET_STRIKE_HOLD:
        if (now - s_t0 >= THROW_HIT_BEAT_MS) {
            Servo_JumpTo(SERVO_CH2, THROW_REST_US);     /* 击打后立即收回，保持 300ms */
            s_t0 = now;
            s_state = TURRET_STRIKE_RETURN;
        }
        break;

    case TURRET_STRIKE_RETURN:
        if (now - s_t0 >= THROW_HIT_BEAT_MS) {
            if (s_strike_cnt < THROW_HIT_TIMES) {
                s_strike_cnt++;
                Servo_JumpTo(SERVO_CH2, THROW_STRIKE_US);   /* 继续下一次击打 */
                s_t0 = now;
                s_state = TURRET_STRIKE_HOLD;
                Debug_Printf("[TURRET] strike %d/%d -> %dus\r\n",
                             (int)s_strike_cnt, (int)THROW_HIT_TIMES, (int)THROW_STRIKE_US);
            } else {
                Servo_SetUS(SERVO_CH1, TURRET_HOME_US);     /* 4 次打完、收回后再转盘回中 */
                s_t0 = now;
                s_state = TURRET_THROW_HOME;
            }
        }
        break;

    case TURRET_THROW_HOME:
        if (Servo_GetUS(SERVO_CH1) == Servo_GetTargetUS(SERVO_CH1)) {
            s_state = TURRET_IDLE;
            Debug_Printf("[TURRET] throw done slot=%d\r\n", (int)s_target_slot);
        }
        break;

    case TURRET_IDLE:
    default:
        break;
    }
}
