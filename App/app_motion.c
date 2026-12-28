/**
 * app_motion.c - 航线运动原语（编码器闭环，非阻塞）
 * 直行：里程计目标 = |mm| * COUNTS_PER_MM，末端 MOVE_DECEL_MM 减速，
 *       到位 Chassis_Stop() 刹停 MOT_SETTLE_MS 稳定后置 done。
 * 转向：原地差速，平均绝对计数 >= TURN_LEFT/RIGHT_90_COUNTS 即 90 度
 *       （无 IMU，角度全靠这两个标定值，左右分开便于补偿电机不对称）。
 * 超声波只读 Line_GetSonarCM() 缓存值（100ms 档更新），绝不阻塞 20ms 环。
 */
#include "app_motion.h"
#include "app_config.h"
#include "app_chassis.h"
#include "app_line.h"
#include "bsp_track.h"
#include "stm32f1xx_hal.h"

typedef enum {
    MOT_IDLE = 0,
    MOT_RUN,
    MOT_SETTLE
} MotPhase_t;

static MotPhase_t s_phase   = MOT_IDLE;
static int8_t     s_turn    = 0;        /* 0=直行；+1左 -1右 */
static uint8_t    s_pivot   = 0;        /* 1=单轮枢轴转向（左轮不动，右轮前进） */
static int8_t     s_reverse = 0;
static uint8_t    s_flags   = 0;
static int32_t    s_target  = 0;        /* 目标计数（平均绝对值） */
static uint16_t   s_sonar   = 0;        /* 提前停距离 mm，0=不用 */
static uint32_t   s_t0      = 0;
static uint8_t    s_done    = 0;
static uint32_t   s_trk_seen_t = 0;     /* 最近一次看到引导线时刻（虚线空档保持用） */
static float      s_trim_acc = 0.0f;    /* 直行防右偏小数补偿累加器 */
static uint32_t   s_sonar_seq0 = 0;     /* 本段启动时的超声采样序号，必须等新回波后才启用超声停 */

static int32_t Abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static void Finish(void)
{
    Chassis_Stop();                     /* 刹停保持 */
    s_phase = MOT_SETTLE;
    s_t0 = HAL_GetTick();
}

void Motion_MoveMM(int32_t mm, uint8_t flags, uint16_t sonar_stop_mm)
{
    s_turn    = 0;
    s_pivot   = 0;
    s_reverse = (mm < 0) ? 1 : 0;
    s_flags   = flags;
    s_target  = (int32_t)((float)Abs32(mm) * COUNTS_PER_MM);
    s_sonar   = sonar_stop_mm;
    s_done    = 0;
    Chassis_ResetOdom();
    s_phase   = MOT_RUN;
    s_t0      = HAL_GetTick();
    /* 新一段走位重新看线：不沿用上一腿残留的偏差保持窗口 */
    s_trk_seen_t = HAL_GetTick() - (uint32_t)TRACK_GAP_HOLD_MS - 1U;
    s_trim_acc = 0.0f;
    s_sonar_seq0 = Line_GetSonarSeq();
}

void Motion_Turn90Counts(int8_t dir, int32_t counts)
{
    s_turn    = (dir >= 0) ? 1 : -1;
    s_pivot   = 0;
    s_reverse = 0;
    s_flags   = 0;
    s_target  = counts;
    if (s_target <= 0) { s_target = 1; }
    s_sonar   = 0;
    s_done    = 0;
    Chassis_ResetOdom();
    s_phase   = MOT_RUN;
    s_t0      = HAL_GetTick();
}

void Motion_Turn90(int8_t dir)
{
    Motion_Turn90Counts(dir, (dir >= 0) ? TURN_LEFT_90_COUNTS : TURN_RIGHT_90_COUNTS);
}

/* B 区投球后左转：左轮目标 0 保持不动，只让右轮正转绕左轮转 90° */
void Motion_TurnPivotLeft90(void)
{
    s_turn    = 1;
    s_pivot   = 1;
    s_reverse = 0;
    s_flags   = 0;
    s_target  = (int32_t)TURN_LEFT_90_COUNTS * 2;   /* 绕左轮枢轴转 90°，右轮走 2 倍单轮 90° 计数 */
    if (s_target <= 0) { s_target = 1; }
    s_sonar   = 0;
    s_done    = 0;
    Chassis_ResetOdom();
    s_phase   = MOT_RUN;
    s_t0      = HAL_GetTick();
}

void Motion_Update20ms(void)
{
    int32_t l, r, prog;

    if (s_phase == MOT_IDLE) {
        return;
    }
    if (s_phase == MOT_SETTLE) {
        if (HAL_GetTick() - s_t0 >= MOT_SETTLE_MS) {
            s_phase = MOT_IDLE;
            s_done  = 1;
        }
        return;
    }

    Chassis_GetOdom(&l, &r);
    prog = (Abs32(l) + Abs32(r)) / 2;

    /* ---------- 转向（原地差速 / 单轮枢轴） ---------- */
    if (s_turn != 0) {
        if (s_pivot != 0) {
            Chassis_SetTargetCounts(0, (int16_t)TURN_SPEED);   /* 左轮不动，右轮正转 */
            prog = Abs32(r);
        } else {
            Chassis_SetTargetCounts((int16_t)(-s_turn * TURN_SPEED),
                                   (int16_t)( s_turn * TURN_SPEED));
        }
        if (prog >= s_target) {
            Finish();
        }
        return;
    }

    /* ---------- 直行 / 倒车 ---------- */
    /* 超声波提前停（只读缓存值，不阻塞；必须等到本段启动后的新采样，避免转弯前旧回波误停） */
    if ((s_sonar != 0) && (Line_GetSonarSeq() != s_sonar_seq0)) {
        float cm = Line_GetSonarCM();
        if (cm > 0.5f && (uint16_t)(cm * 10.0f) <= s_sonar) {
            Finish();
            return;
        }
    }

    {
        int16_t spd;
        int16_t v;
        int16_t corr = 0;
        int16_t bias = 0;
        float   trk_err;

        /* 末端减速：距目标 MOVE_DECEL_MM 内切慢速爬行 */
        if ((s_target - prog) <= (int32_t)(MOVE_DECEL_MM * COUNTS_PER_MM)) {
            spd = MOVE_SLOW_SPEED;
        } else {
            spd = MOVE_SPEED;
        }
        v = s_reverse ? (int16_t)-spd : spd;

        /* 循迹微纠（前进/倒车均可开启，仅虚线段开启）：
         * 每拍无条件刷新 Track_GetError，避免 s_lost 只在 500ms 调试打印才更新的滞后；
         * 虚线空档脱线后 TRACK_GAP_HOLD_MS 内沿用上次偏差继续纠偏。
         * 倒车时 v 为负，corr 仍按 vL=v+corr / vR=v-corr 叠加（与前进同转向方向修正）。 */
        trk_err = Track_GetError();
        if (!Track_IsLineLost()) {
            s_trk_seen_t = HAL_GetTick();
        }
        if ((s_flags & MOT_FLAG_TRACK) &&
            (!Track_IsLineLost() ||
             ((HAL_GetTick() - s_trk_seen_t) <= (uint32_t)TRACK_GAP_HOLD_MS))) {
            float c = trk_err * MOT_TRACK_GAIN;
            if (c >  MOT_TRACK_MAX) { c =  MOT_TRACK_MAX; }
            if (c < -MOT_TRACK_MAX) { c = -MOT_TRACK_MAX; }
            corr = (int16_t)c;
        }

        /* 直行防偏：前进用 MOVE_STRAIGHT_TRIM_COUNTS，倒车单独用 MOVE_REVERSE_TRIM_COUNTS（二者互不影响） */
        {
            float trim_cfg = (v > 0) ? MOVE_STRAIGHT_TRIM_COUNTS
                            : ((v < 0) ? MOVE_REVERSE_TRIM_COUNTS : 0.0f);
            if (trim_cfg != 0.0f) {
                float trim = (trim_cfg > 0.0f) ? trim_cfg : -trim_cfg;
                s_trim_acc += trim;
                if (s_trim_acc >= 1.0f) {
                    s_trim_acc -= 1.0f;
                    bias = (trim_cfg > 0.0f) ? 1 : -1;
                }
            }
        }

        Chassis_SetTargetCounts((int16_t)(v + corr - bias), (int16_t)(v - corr + bias));
        if (prog >= s_target) {
            Finish();
        }
    }
}

uint8_t Motion_IsDone(void)
{
    return s_done;
}

uint8_t Motion_IsActive(void)
{
    return (s_phase != MOT_IDLE) ? 1U : 0U;
}

uint8_t Motion_IsRunning(void)
{
    return ((s_phase == MOT_RUN) && (s_done == 0U)) ? 1U : 0U;
}

int32_t Motion_GetRemainingCounts(void)
{
    int32_t l = 0, r = 0, prog, rem;

    if (s_phase != MOT_RUN) {
        return 0;
    }
    Chassis_GetOdom(&l, &r);
    if (s_pivot != 0U) {
        prog = Abs32(r);
    } else {
        prog = (Abs32(l) + Abs32(r)) / 2;
    }
    rem = s_target - prog;
    return (rem > 0) ? rem : 0;
}

void Motion_Abort(void)
{
    Chassis_Stop();
    s_phase = MOT_IDLE;
    s_done  = 1;
}
