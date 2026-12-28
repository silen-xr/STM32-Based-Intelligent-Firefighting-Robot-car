/**
 * app_line.c - 引导线循迹 + 开阔区超声测距导航
 *
 * 场地 225x360cm、车身 300x300mm。导航策略（不全部依赖循迹）：
 *   1) 五路传感器看到中间虚线（引导线）-> 五路加权偏差 + 位置式 PID 循迹
 *   2) 短暂丢线（虚线空档，< LINE_LOST_GRACE_MS）-> 慢速直行等线回来
 *   3) 长时间无线（开阔区）-> 超声测距导航：
 *      前方 < OBSTACLE_CM 停车 -> 原地定角转90度(NAV_TURN_COUNTS) -> 直行
 *   4) 开阔区行驶 OPEN_RESEEK_MS 仍没线 -> 原地转一圈找线，找不到继续直行
 *
 * 防碰墙（300x300mm 车身）：原地转扫掠半径 = sqrt(300^2+300^2)/2 ≈ 212mm
 *   （车体外接圆）。车头距墙 40cm 停车时，车中心距墙 55cm，转弯中车角离墙
 *   >= 550-212 = 338mm，留足余量，不会碰到墙体。
 *
 * 循迹：Track_GetError() 加权偏差(-2~+2) -> 位置式 PID -> 轮速差 turn
 *       vL = v + turn, vR = v - turn（err>0 线偏右 -> 右转）
 */
#include "app_line.h"
#include "app_config.h"
#include "app_pid.h"
#include "app_chassis.h"
#include "bsp_track.h"
#include "bsp_sonar.h"

typedef enum {
    NAV_FOLLOW = 0,   /* 有线：PID 循迹 */
    NAV_GAP,          /* 虚线空档：慢速直行 */
    NAV_FWD,          /* 开阔区直行（测距避障） */
    NAV_TURN,         /* 近墙：停车原地转找开阔方向 */
    NAV_RESEEK        /* 开阔区太久没线：转圈找线 */
} NavPhase_t;

static PID_Pos_t  s_pid;
static float      s_dist_cm  = 0.0f;
static uint8_t    s_obst_cnt = 0;      /* 近障确认计数(100ms/次) */
static NavPhase_t s_nav = NAV_FOLLOW;
static uint32_t   s_t0 = 0;            /* 阶段计时（转向前停车/转圈超时） */
static uint32_t   s_lost_t0 = 0;       /* 丢线起点 */
static uint32_t   s_open_t0 = 0;       /* 进开阔区起点（周期找线） */
static uint32_t   s_fwd_t0 = 0;        /* 进入 NAV_FWD 起点（转弯后直行缓冲） */
static uint32_t   s_start_t0 = 0;      /* 启动缓冲起点（防把启动区标记当线） */
static uint32_t   s_sonar_seq = 0;     /* 超声波采样序号（供运动层判断回波是否已刷新） */

void Line_Init(void)
{
    PID_PosInit(&s_pid, LINE_KP, LINE_KI, LINE_KD, LINE_I_MAX, LINE_TURN_MAX);
    s_nav = NAV_FOLLOW;
    s_dist_cm = 0.0f;
    s_obst_cnt = 0;
}

void Line_Start(void)
{
    PID_PosReset(&s_pid);
    s_nav = NAV_FOLLOW;
    s_obst_cnt = 0;
    s_start_t0 = HAL_GetTick();
}

void Line_Stop(void)
{
    s_nav = NAV_FOLLOW;
    s_obst_cnt = 0;
    Chassis_Stop();
}

void Line_Poll100ms(void)
{
    s_dist_cm = Sonar_GetDistanceCM();
    s_sonar_seq++;
}

uint8_t Line_IsAvoiding(void)
{
    return (s_nav == NAV_TURN || s_nav == NAV_RESEEK) ? 1U : 0U;
}

float Line_GetSonarCM(void)
{
    return s_dist_cm;
}

uint32_t Line_GetSonarSeq(void)
{
    return s_sonar_seq;
}

static float AbsF(float v)
{
    return (v < 0.0f) ? -v : v;
}

static int32_t AbsL(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* 导航相位字符（OLED 调试用）：F循迹 G空档 W开阔 T转弯 R找线 */
char Line_NavPhaseChar(void)
{
    switch (s_nav) {
    case NAV_FOLLOW: return 'F';
    case NAV_GAP:    return 'G';
    case NAV_FWD:    return 'W';
    case NAV_TURN:   return 'T';
    default:         return 'R';
    }
}

/* 原地转找方向（dir=+1 右转：左轮正、右轮负） */
static void NavRotate(int32_t dir)
{
    Chassis_SetTargetCounts((int16_t)(dir * NAV_TURN_SPEED),
                            (int16_t)(-dir * NAV_TURN_SPEED));
}

void Line_Update20ms(void)
{
    float    err, turn, v, slow;
    int32_t  l, r;
    uint32_t now = HAL_GetTick();
    uint8_t  mask = Track_GetMask();

    /* 启动缓冲：刚启动时只直行、忽略循迹，防止把启动区标记/胶带当引导线 */
    if ((now - s_start_t0) < LINE_START_GRACE_MS) {
        mask = 0;
    }

    /* ============ 1. 看到引导线：五路 PID 循迹 ============ */
    /* 转弯中不交出控制权：必须转够定角才退出。否则转到一半被虚线打断、
       连转多个小角度，合计约等于掉头（NAV_TURN_COUNTS 永远到不了） */
    if (mask != 0 && s_nav != NAV_TURN) {
        s_nav = NAV_FOLLOW;

        err  = Track_GetError();
        turn = PID_PosUpdate(&s_pid, err);

        /* 弯道降速：偏差越大速度越低 */
        slow = 1.0f - LINE_SLOW_RATIO * (AbsF(err) / 2.0f);
        if (slow < 0.4f) {
            slow = 0.4f;
        }
        v = LINE_V_MMPS * slow;

        /* 近距离减速 */
        if (s_dist_cm > 0.5f && s_dist_cm < SLOW_DIST_CM) {
            v *= 0.5f;
        }

        /* 循迹中前方近墙同样立刻转开，防碰墙（转弯后缓冲期内不触发） */
        if ((now - s_fwd_t0 >= NAV_TURN_GRACE_MS) &&
            (s_dist_cm > 0.5f) && (s_dist_cm < OBSTACLE_CM)) {
            if (s_obst_cnt < 255) {
                s_obst_cnt++;
            }
            if (s_obst_cnt >= OBSTACLE_CONFIRM_CNT) {
                s_nav = NAV_TURN;
                s_t0 = now;
                Chassis_Stop();
                return;
            }
        } else {
            s_obst_cnt = 0;
        }

        Chassis_SetVelocityLR(v + turn, v - turn);
        return;
    }

    /* ============ 2. 没线 ============ */
    if (s_nav == NAV_FOLLOW) {
        s_nav = NAV_GAP;
        s_lost_t0 = now;
        PID_PosReset(&s_pid);
    }

    switch (s_nav) {
    case NAV_GAP:                       /* 虚线空档：慢速直行等线回来 */
        Chassis_SetTargetCounts(OPEN_NAV_SPEED, OPEN_NAV_SPEED);
        if (now - s_lost_t0 >= LINE_LOST_GRACE_MS) {
            s_nav = NAV_FWD;
            s_open_t0 = now;
            s_fwd_t0 = now;
        }
        break;

    case NAV_FWD:                       /* 开阔区直行 + 前方测距避障 */
        Chassis_SetTargetCounts(OPEN_NAV_SPEED, OPEN_NAV_SPEED);
        /* 转弯后缓冲期内不触发近墙转向，防止连转两个90度变成掉头 */
        if ((now - s_fwd_t0 >= NAV_TURN_GRACE_MS) &&
            (s_dist_cm > 0.5f) && (s_dist_cm < OBSTACLE_CM)) {
            if (s_obst_cnt < 255) {
                s_obst_cnt++;
            }
            if (s_obst_cnt >= OBSTACLE_CONFIRM_CNT) {
                s_nav = NAV_TURN;
                s_t0 = now;
                Chassis_Stop();
            }
        } else {
            s_obst_cnt = 0;
        }
        if ((s_nav == NAV_FWD) && (now - s_open_t0 >= OPEN_RESEEK_MS)) {
            s_nav = NAV_RESEEK;         /* 太久没见线，转一圈找引导线 */
            s_t0 = now;
        }
        break;

    case NAV_TURN:                      /* 停车 -> 定角转90度 -> 直行 */
        if (now - s_t0 < NAV_STOP_MS) {
            Chassis_Stop();             /* 先刹住再转 */
            Chassis_ResetOdom();
            break;
        }
        NavRotate(NAV_TURN_DIR);
        Chassis_GetOdom(&l, &r);
        if (((AbsL(l) + AbsL(r)) / 2 >= NAV_TURN_COUNTS) ||
            (now - s_t0 >= NAV_TURN_TIMEOUT_MS)) {
            s_nav = NAV_FWD;            /* 转够90度（超时兜底防卡死） */
            s_open_t0 = now;
            s_fwd_t0 = now;
            s_obst_cnt = 0;             /* 清掉近墙确认计数，重新计 */
        }
        break;

    case NAV_RESEEK:                    /* 原地转圈找线（看到线由上面接管） */
        if (now - s_t0 >= RESEEK_TIMEOUT_MS) {
            s_nav = NAV_FWD;
            s_open_t0 = now;
            s_fwd_t0 = now;
            s_obst_cnt = 0;
            break;
        }
        NavRotate(-NAV_TURN_DIR);
        break;

    default:
        s_nav = NAV_GAP;
        break;
    }
}
