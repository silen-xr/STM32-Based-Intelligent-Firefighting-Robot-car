/**
 * app_route.c - 比赛航线执行器：正交航点 W0~W16 + 分支 A/B
 *
 * 每条腿 = [转角 ±90/0] -> [走位 前进/倒车/原地] -> [到点动作]：
 *   W3        取球识色（停车等待 W3_BALL_PAUSE_MS 放球 -> TCS34725 -> Color_Classify）
 *   W7        朝北对 P1：向前 10cm(W7_ADV_MM) 检测并记录 p1，检测到火启动风机 5s 灭火，检测完倒车 10cm 回原位
 *   W11       中央 P5 检测+灭火（固定火源，到点报警并开风机 5s）
 *   W13 后置  排除法锁定目标球色，选分支 A（灭 P4）/ B（直返）
 *   W14       投球（SERVO2）
 *   W15c      分支 A：P4 检测，检测到火（或排除法判定默认点燃）启动风机 5s 灭火
 *   W16       终止区（DONE）
 *
 * 无 IMU：全部正交转向+直线+倒车，转向角度由
 * TURN_LEFT_90_COUNTS / TURN_RIGHT_90_COUNTS 标定。
 * 火焰检测按连续 FLAME_CONFIRM_CNT 帧有效才置位（滤环境光闪烁），
 * 扇区扫描 FIRE_SCAN_MS 内无有效触发记 0。
 */
#include "app_route.h"
#include "app_config.h"
#include "app_motion.h"
#include "app_chassis.h"
#include "app_line.h"
#include "app_state.h"
#include "app_debug.h"
#include "app_fire.h"
#include "app_turret.h"
#include "bsp_flame.h"
#include "bsp_fan.h"
#include "bsp_buzzer.h"
#include "bsp_color.h"
#include "stm32f1xx_hal.h"

/* ---------- 到点动作编码 ---------- */
#define ACT_NONE     0U
#define ACT_SCAN     1U    /* W3  取球识色 */
#define ACT_FIRE1    2U    /* W7  检测，记 p1；检测到火开风机 5s 灭火 */
#define ACT_FIRE2    3U    /* W9  检测，记 p2；检测到火开风机 5s 灭火 */
#define ACT_FIRE3    4U    /* W13 检测，记 p3 + 排除法定色（保持直行朝东，不转向）；检测到火开风机 5s 灭火 */
#define ACT_FIRE_NR  5U    /* W15c P4 检测，不记录；检测到火/默认点燃开风机 5s 灭火 */
#define ACT_THROW    6U    /* W14 投球 */
#define ACT_FINISH   7U    /* 终点 */
#define ACT_FIRE_P5  8U    /* W11 P5 固定火源，到点报警并开风机 5s 灭火 */
#define ACT_W2_PAUSE 9U    /* W2 到点短停，停一下再继续直行去 W3 */

static uint8_t IsFireAct(uint8_t act)
{
    return ((act >= ACT_FIRE1 && act <= ACT_FIRE_NR) || (act == ACT_FIRE_P5)) ? 1U : 0U;
}

typedef struct {
    int8_t   turn;        /* +1=左90 -1=右90 0=不转 */
    int32_t  move_mm;     /* +前进 -倒车 0=原地 */
    uint16_t sonar_mm;    /* 超声波提前停距离，0=不用 */
    uint8_t  flags;       /* MOT_FLAG_TRACK 等 */
    uint8_t  act;         /* 到点动作 */
} Leg_t;

/* ---------- 主线 W0 -> W14（new.md §4.1 横向 3600x2250 视角） ----------
   2026-12-21 按 new.md §4 重建航线：W0 启动区中心 (3400,2050) 朝西出发，
   W0->W1 直行 -> W1 不转向直达 W3（取消 W2 处两次转向，直线朝西取球）。
   车体：长 280mm，轮距 300mm（见 app_config.h CAR_LENGTH_MM/WHEEL_TRACK_MM）。 */
static const Leg_t s_main[] = {
    {  0,  W1_DIST_MM,  0, 0, ACT_NONE     }, /* W0->W1 朝西直行至 X=1900 */
    {  0,  W2_DIST_MM,  0, 0, ACT_W2_PAUSE }, /* W1->W2 不转向，到 W2 处短停 W2_PAUSE_MS */
    {  0,  W3_DIST_MM,  0, 0, ACT_SCAN     }, /* W2->W3 朝西直行进标定区 A 取球 */
    {  0, -W4_DIST_MM,  0,              0,               ACT_NONE    }, /* W3->W4 倒车退 P1 隔板东侧 */
    { +1,  W5_DIST_MM,  0,              0,               ACT_NONE    }, /* W4->W5 左转朝南绕 P1 隔板端(900,900) */
    { -1,  W6_DIST_MM,  0,              0,               ACT_NONE    }, /* W5->W6 右转朝西 */
    { -1,  0,           0,              0,               ACT_FIRE1   }, /* W6->W7 右转朝北对 P1 */
    { +1,  W8_DIST_MM,  0,              0,               ACT_NONE    }, /* W7->W8 左转朝西至 X=300 */
    { +1,  W9_DIST_MM,  0,               0,            ACT_FIRE2  }, /* W8->W9 左转朝南，按里程南下 300mm 对 P2（停用超声波提前停，避免沿用转弯前旧回波提前结束） */
    { +1, W10_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_NONE    }, /* W9->W10 左转朝东沿 Y=300 */
    { +1, W11_DIST_MM, W11_SONAR_STOP_MM, MOT_FLAG_TRACK, ACT_FIRE_P5 }, /* W10->W11 左转朝北沿 X=1900 灭 P5 */
    {  0,-W12_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_NONE    }, /* W11->W12 倒车回路口（启用循迹微纠） */
    { -1, W13_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_FIRE3   }, /* W12->W13 右转朝东沿 Y=300，P3+定色 */
    {  0, W14_DIST_MM,  W14_SONAR_STOP_MM, MOT_FLAG_TRACK, ACT_THROW   }, /* W13->W14 东进右下角 B 区投球：超声 10cm 或里程先到先停 */
};

/* ---------- 返程分支 A：P4 必燃（new.md §4.2） ---------- */
static const Leg_t s_branchA[] = {
    { +1, WA1_DIST_MM, 0, 0, ACT_NONE    },  /* W15a 左转朝北沿 X=3400 */
    { +1, WA2_DIST_MM, 0, 0, ACT_NONE    },  /* W15b 左转朝西 */
    { -1, WA3_DIST_MM, 0, 0, ACT_FIRE_NR },  /* W15c 右转朝北对 P4（检测，检测到火/默认点燃开风机 5s） */
    { +1, WA4_DIST_MM, 0, 0, ACT_NONE    },  /* W15d 左转朝西 */
    { -1, WA5_DIST_MM, 0, 0, ACT_NONE    },  /* W15e 右转朝北切 Y=1800 */
    { -1, WA6_DIST_MM, 0, 0, ACT_NONE    },  /* W15f 右转朝东至 X=3400 */
    { +1, WA7_DIST_MM, WA7_SONAR_STOP_MM, 0, ACT_FINISH },  /* W16 左转朝北入终止框（超声波 10cm 停） */
};

/* ---------- 返程分支 B：P4 未燃（new.md §4.3） ---------- */
static const Leg_t s_branchB[] = {
    { +1, WB1_DIST_MM, WB1_SONAR_STOP_MM, 0, ACT_FINISH },  /* W16 左转朝北直冲终止框：超声 10cm 或里程先到先停 */
};

/* ---------- 运行时 ---------- */
static const Leg_t *s_tab     = s_main;
static uint8_t      s_tab_len = (uint8_t)(sizeof(s_main) / sizeof(s_main[0]));
static uint8_t      s_idx     = 0;
static uint8_t      s_phase   = 0;      /* 0=转 1=走 2=动作 */
static uint8_t      s_done    = 0;
static uint8_t      s_leg_t0_valid = 0;
static uint32_t     s_leg_t0  = 0;

/* 火焰点位记录（1=点燃 0=未燃） */
static uint8_t      s_p1 = 0, s_p2 = 0, s_p3 = 0;
static uint8_t      s_p4_lit = 0;           /* 排除法默认：P1~P3 只测到 2 个火时，P4 视为点燃 */
static uint8_t      s_p4_seen = 0;          /* OLED 显示用：P4 点位已检测/默认确认 */
static uint8_t      s_p5_seen = 0;          /* OLED 显示用：P5 点位已检测到火源 */
static char         s_ball_picked  = '-';   /* W3 实测球色 */
static char         s_ball_target  = '-';   /* 排除法目标球色 */
static uint8_t      s_branch_b     = 0;

/* 动作子状态机 */
static uint8_t      s_act     = ACT_NONE;
static uint8_t      s_act_ph  = 0;      /* 0=前置 1=扫描 2=吹风 3=复检 4=后置 */
static uint8_t      s_pre     = 0;
static uint8_t      s_fire_cnt = 0, s_fire_seen = 0, s_retry = 0;
static uint8_t      s_p_logged = 0;   /* 本点位已记录（每点位只记录一次） */
static uint32_t     s_t0      = 0;

/* W12->W14 运动中火焰检测：停车->报警->吹风->复检->续走 */
static uint8_t      s_p3_alarm_done = 0;    /* P3 已检测并处理过报警，防止同一点位重复鸣叫 */
static uint8_t      s_mf_active = 0;        /* 1=正在执行运动中检测到火的停车灭火流程 */
static uint8_t      s_mf_phase  = 0;        /* 0=等停稳 1=吹风 2=复检 */
static uint8_t      s_mf_kind   = 0;        /* 0=直行段 1=转向段 */
static uint8_t      s_mf_do_alarm = 0;      /* 本次是否需要补响 P3 报警 */
static uint8_t      s_mf_retry  = 0;
static uint8_t      s_mf_fire_cnt = 0, s_mf_fire_seen = 0;
static int8_t       s_mf_turn_dir = 0;
static int32_t      s_mf_rem_counts = 0;
static int32_t      s_mf_rem_mm = 0;
static uint32_t     s_mf_t0 = 0;
static uint8_t      s_mf_guard = 0;         /* 灭火后续走防复触发：先连续无火 400ms 再重新武装 */
static uint8_t      s_mf_clear_cnt = 0;

static void NextLeg(void);

/* ---------- 排除法判色（§2.3） ---------- */
static void Decide(void)
{
    uint8_t lit = (uint8_t)(s_p1 + s_p2 + s_p3);

    if (lit == 3U) {
        /* P1、P2、P3 全检测到火 -> P4 未燃，编码 1110 = 14 -> 蓝色，投球后分支 B 直接返回 */
        s_ball_target = 'B';
        s_branch_b    = 1U;
        s_p4_lit      = 0U;
    } else if (lit == 2U) {
        /* P1~P3 只检测到 2 个火 -> 默认 P4 是火源，投球后按分支 A 去 P4 报警再返回 */
        s_p4_lit   = 1U;
        s_branch_b = 0U;
        if (!s_p1) {
            s_ball_target = 'R';   /* 0111 = 7  红 */
        } else if (!s_p2) {
            s_ball_target = 'R';   /* 1011 = 11 红 */
        } else {
            s_ball_target = 'Y';   /* 1101 = 13 黄 */
        }
    } else {
        s_ball_target = '-';       /* 异常组合保底直返 */
        s_branch_b    = 1U;
        s_p4_lit      = 0U;
    }
    Debug_Printf("[ROUTE] p=%d%d%d lit=%d -> ball=%c branch=%c p4_lit=%d\r\n",
                 s_p1, s_p2, s_p3, (int)lit, s_ball_target,
                 s_branch_b ? 'B' : 'A', (int)s_p4_lit);
    /* 颜色扫描已移到 W14（B 区），这里只锁定目标球色 */
}

/* ---------- 动作 ---------- */
static void StartAct(uint8_t act)
{
    s_act      = act;
    s_act_ph   = 0;
    s_pre      = 0;
    s_fire_cnt = 0;
    s_fire_seen = 0;
    s_retry    = 0;
    s_p_logged = 0;
    s_t0       = HAL_GetTick();
    s_leg_t0   = s_t0;              /* 动作阶段独立计时：避免吹风/转向叠加把整条腿的 25s 超时吃满 */
    /* 新规：蜂鸣器只在车停稳时响 —— 检测窗口推迟到 phase 0 所有前置走位/转向完成、停稳扫描时再打开 */
}

static void ActDone(void)
{
    if (IsFireAct(s_act)) {
        Fire_PointDone();           /* 关闭点位窗口：出点位后余火不再触发 */
    }
    Fan_Off();
    s_act = ACT_NONE;
    s_idx++;
    NextLeg();
}

static void RecordP(uint8_t hit)
{
    char tag = 0;
    if (s_p_logged) {               /* 只记录一次：同一重复检测直接忽略 */
        return;
    }
    s_p_logged = 1;
    if (s_act == ACT_FIRE1)      { s_p1 = hit; tag = '1'; }
    else if (s_act == ACT_FIRE2) { s_p2 = hit; tag = '2'; }
    else if (s_act == ACT_FIRE3) { s_p3 = hit; tag = '3'; if (hit) { s_p3_alarm_done = 1U; } }
    if (tag != 0) {
        Debug_Printf("[ROUTE] fire %c = %d\r\n", tag, (int)hit);
    }
}

static void SampleFlame(void)
{
    if (Flame_GetMask() != 0) {
        if (s_fire_cnt < 255) { s_fire_cnt++; }
        if (s_fire_cnt >= FLAME_CONFIRM_CNT) { s_fire_seen = 1; }
    } else {
        s_fire_cnt = 0;
    }
}

/* ---------- W12->W14 运动中检测到火焰：立即停车报警灭火，完成后续走 ---------- */
static void MovingFireStart(const Leg_t *leg, uint32_t now)
{
    int32_t mm;

    s_mf_rem_counts = Motion_GetRemainingCounts();
    s_mf_kind = (s_phase == 0U) ? 1U : 0U;      /* phase0=转向中，phase1=直行中 */
    s_mf_turn_dir = leg->turn;
    if (s_mf_kind == 0U) {
        mm = (int32_t)((float)s_mf_rem_counts / COUNTS_PER_MM + 0.5f);
        if ((mm <= 0) && (s_mf_rem_counts > 0)) { mm = 1; }
        s_mf_rem_mm = mm;
    } else {
        s_mf_rem_mm = 0;
    }

    Motion_Abort();             /* 立即停车并结束当前运动段 */
    Chassis_Stop();

    s_mf_do_alarm = 0;
    if (s_p3_alarm_done == 0U) {
        /* W12~W14 检测到的火焰按 P3 点位处理；排除法需同步更新目标球色/分支 */
        s_p3 = 1U;
        s_p3_alarm_done = 1U;
        s_mf_do_alarm = 1U;
        Debug_Printf("[ROUTE] fire 3 = 1 (moving W12-W14)\r\n");
        Decide();
    }

    s_mf_retry = 0;
    s_mf_fire_cnt = 0;
    s_mf_fire_seen = 0;
    s_mf_phase = 0;
    s_mf_t0 = now;
    s_mf_active = 1U;
    s_leg_t0 = now;
    Debug_Printf("[ROUTE] moving fire stop kind=%c rem=%ld\r\n",
                 (s_mf_kind != 0U) ? 'T' : 'M',
                 (long)((s_mf_kind != 0U) ? s_mf_rem_counts : s_mf_rem_mm));
}

static void MovingFireUpdate(uint32_t now)
{
    s_leg_t0 = now;             /* 运动中灭火流程不计入单步超时 */

    if (s_mf_phase == 0U) {     /* 先等车停稳，再报警/开风机 */
        if (now - s_mf_t0 >= MOT_SETTLE_MS) {
            if (s_mf_do_alarm != 0U) {
                Fire_ForceAlarm();
                Fire_PointDone();
            }
            Chassis_Stop();
            Fan_On();
            Debug_Printf("[ROUTE] moving fire -> fan %dms\r\n", (int)EXTINGUISH_BLOW_MS);
            s_mf_phase = 1U;
            s_mf_t0 = now;
        }
        return;
    }

    if (s_mf_phase == 1U) {     /* 吹风 */
        if (now - s_mf_t0 >= EXTINGUISH_BLOW_MS) {
            Fan_Off();
            s_mf_fire_cnt = 0;
            s_mf_fire_seen = 0;
            s_mf_phase = 2U;
            s_mf_t0 = now;
        }
        return;
    }

    /* 复检：复燃补吹 1 次，然后继续原航线 */
    if (Flame_GetMask() != 0U) {
        if (s_mf_fire_cnt < 255U) { s_mf_fire_cnt++; }
        if (s_mf_fire_cnt >= FLAME_CONFIRM_CNT) { s_mf_fire_seen = 1U; }
    } else {
        s_mf_fire_cnt = 0U;
    }
    if (now - s_mf_t0 >= EXTINGUISH_RECHECK_MS) {
        if ((s_mf_fire_seen != 0U) && (s_mf_retry < 1U)) {
            s_mf_retry++;
            s_mf_fire_cnt = 0U;
            s_mf_fire_seen = 0U;
            Chassis_Stop();
            Fan_On();
            s_mf_phase = 1U;
            s_mf_t0 = now;
            return;
        }

        Fan_Off();
        s_mf_active = 0U;
        s_mf_guard = 1U;
        s_mf_clear_cnt = 0U;
        if (s_mf_kind != 0U) {
            Motion_Turn90Counts(s_mf_turn_dir, (s_mf_rem_counts > 0) ? s_mf_rem_counts : 1);
        } else {
            Motion_MoveMM(s_mf_rem_mm, s_tab[s_idx].flags, s_tab[s_idx].sonar_mm);
        }
        s_leg_t0_valid = 1U;
        s_leg_t0 = now;
        Debug_Printf("[ROUTE] moving fire done -> resume %s rem=%ld\r\n",
                     (s_mf_kind != 0U) ? "turn" : "move",
                     (long)((s_mf_kind != 0U) ? s_mf_rem_counts : s_mf_rem_mm));
    }
}

static void MovingFireWatch(uint32_t now)
{
    uint8_t mask;
    uint8_t on_leg;

    if (s_mf_guard != 0U) {
        if (Flame_GetMask() == 0U) {
            if (s_mf_clear_cnt < 255U) { s_mf_clear_cnt++; }
            if (s_mf_clear_cnt >= 20U) {        /* 连续 20*20ms=400ms 无火才重新武装 */
                s_mf_guard = 0U;
                s_mf_clear_cnt = 0U;
            }
        } else {
            s_mf_clear_cnt = 0U;
        }
    }
    if (s_mf_guard != 0U) {
        return;
    }

    on_leg = ((s_tab == s_main) && ((s_idx == 12U) || (s_idx == 13U)) &&
              (s_phase <= 1U) && (Motion_IsRunning() != 0U)) ? 1U : 0U;
    if (on_leg == 0U) {
        return;
    }
    mask = Flame_GetMask();
    if (mask != 0U) {
        MovingFireStart(&s_tab[s_idx], now);
    }
}

static void UpdateAct(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_act) {

    /* ---- W2 处短停：停稳后略微等待一下，再继续直行去 W3 ---- */
    case ACT_W2_PAUSE:
        if (now - s_t0 < W2_PAUSE_MS) {
            s_leg_t0 = now;             /* 短停等待不计入单步超时 */
            break;
        }
        Debug_Printf("[ROUTE] W2 short pause done\r\n");
        ActDone();
        break;

    /* ---- W3 取球：只停车等待放球，颜色识别移到 W14 B 区 ---- */
    case ACT_SCAN: {
        if (s_act_ph == 0) {            /* 先进标定区 A 停车等待放球 W3_BALL_PAUSE_MS */
            if (now - s_t0 < W3_BALL_PAUSE_MS) {
                s_leg_t0 = now;         /* 放球等待时间不计入单步超时 */
                break;
            }
            s_leg_t0 = now;
            s_act_ph = 1;
            break;
        }
        Debug_Printf("[ROUTE] W3 ball load done (color scan at W14)\r\n");
        ActDone();
        break;
    }

    /* ---- W14 投球：B 区停稳先用 TCS34725 扫描三孔，再转目标孔击打 ---- */
    case ACT_THROW:
        if (s_act_ph == 0) {            /* 到 B 区投球位：立即开始扫描三孔颜色 */
            Turret_ScanStart();
            s_leg_t0 = now;
            s_act_ph = 1;
            Debug_Printf("[ROUTE] W14 scan start\r\n");
            break;
        }
        if (s_act_ph == 1) {            /* 等三孔扫描/转球完成，不等固定 10s 暂停，完成后立即选孔投球 */
            if (Turret_IsBusy()) {
                break;
            }
            /* 目标色没读稳时重扫一次 */
            if ((s_ball_target == 'R' || s_ball_target == 'Y' || s_ball_target == 'B') &&
                (Turret_SelectTarget(s_ball_target) < 0) && (s_retry == 0)) {
                s_retry = 1;
                s_leg_t0 = now;
                Turret_ScanStart();
                Debug_Printf("[ROUTE] W14 target not found, rescan\r\n");
                break;
            }
            s_leg_t0 = now;
            s_act_ph = 2;
            break;
        }
        if (s_act_ph == 2) {            /* 启动转孔+击打状态机 */
            if ((s_ball_target != 'R' && s_ball_target != 'Y' && s_ball_target != 'B') ||
                !Turret_ThrowStart(s_ball_target)) {
                Debug_Printf("[ROUTE] W14 skip throw (target=%c)\r\n", s_ball_target);
                ActDone();
                break;
            }
            s_ball_picked = s_ball_target;
            s_leg_t0 = now;
            s_act_ph = 3;
            break;
        }
        if (!Turret_IsBusy()) {         /* 等击打并回收到位、转盘回中 */
            Debug_Printf("[ROUTE] W14 throw done target=%c\r\n", s_ball_target);
            ActDone();
        }
        break;

    /* ---- 检测 / 灭火（P1~P5 均支持风机灭火：对应点位检测到火后开风机 EXTINGUISH_BLOW_MS） ---- */
    case ACT_FIRE1:
    case ACT_FIRE2:
    case ACT_FIRE3:
    case ACT_FIRE_NR:
    case ACT_FIRE_P5:
        switch (s_act_ph) {

        case 0:                         /* 前置：W7 先前探 10cm；P3 不转向，保持朝东直行 */
            if (s_act == ACT_FIRE1) {
                /* W7 转向朝北完成后：向前运动 W7_ADV_MM(10cm) 再检测火源 */
                if (s_pre == 0) { s_leg_t0 = now; Motion_MoveMM(W7_ADV_MM, 0, 0); s_pre = 1; return; }
                if (s_pre == 1) { if (!Motion_IsDone()) { return; } s_pre = 2; }
            }
            if (s_act == ACT_FIRE_P5) {
                /* P5 固定火源：到预定位置停稳后直接报警一次 + 风机启动 5s 灭火（不依赖火焰传感器）
                   SERVO1(PA8) 已改为转盘舵机，P5 不再驱动扫风舵机 */
                s_p5_seen = 1;
                Fire_ForceAlarm();
                Chassis_Stop();         /* 功率互斥：先确认电机停转刹车，再开风机 */
                Fan_On();
                Debug_Printf("[ROUTE] P5 assumed LIT -> alarm + fan %dms pin=%d\r\n",
                             (int)EXTINGUISH_BLOW_MS, (int)Fan_IsOn());
                s_act_ph = 2;
                s_t0 = now;
                s_leg_t0 = now;
                break;
            }
            Fire_PointBegin();          /* 车已停稳、开始扫描时才开点位窗口：蜂鸣器只在停车时响 */
            s_act_ph = 1;
            s_t0 = now;
            s_leg_t0 = now;
            break;

        case 1:                         /* 扇区扫描采样 */
            SampleFlame();
            if (s_fire_seen) {
                RecordP(1);
                if (s_act == ACT_FIRE_NR) { s_p4_seen = 1; }
                if (s_act == ACT_FIRE_P5) { s_p5_seen = 1; }
                /* P1~P5 任一火源点：确认有火后停车开风机灭火 */
                Chassis_Stop();         /* 功率互斥：电机目标清零并刹车后再开风机 */
                Fan_On();
                s_act_ph = 2;
                s_t0 = now;
                s_leg_t0 = now;
                Debug_Printf("[ROUTE] fire act=%d -> fan %dms pin=%d\r\n",
                             (int)s_act, (int)EXTINGUISH_BLOW_MS, (int)Fan_IsOn());
            } else if (now - s_t0 >= FIRE_SCAN_MS) {
                RecordP(0);
                if (s_act == ACT_FIRE_NR && s_p4_lit != 0) {
                    /* 排除法已默认 P4 为火源：若传感器窗口内没确认到，也保证在 P4 报警并开风机一次 */
                    s_p4_seen = 1;
                    Fire_ForceAlarm();
                    Fire_PointDone();   /* 已按默认点燃报警：关窗，防止后续传感器再触发第二次报鸣 */
                    Chassis_Stop();     /* 功率互斥：先停电机再开风机 */
                    Fan_On();
                    Debug_Printf("[FLAME] P4 assumed LIT -> alarm + fan %dms pin=%d\r\n",
                                 (int)EXTINGUISH_BLOW_MS, (int)Fan_IsOn());
                    s_act_ph = 2;
                    s_t0 = now;
                    s_leg_t0 = now;
                } else {
                    s_act_ph = 4;       /* 本点位未燃：不开风机，直接收尾 */
                }
            }
            break;

        case 2:                         /* 全开鼓风灭火（P1~P5 通用，EXTINGUISH_BLOW_MS） */
            s_leg_t0 = now;             /* 吹风为受控等待，不计入单步运动超时 */
            if (now - s_t0 >= EXTINGUISH_BLOW_MS) {
                Fan_Off();
                s_fire_seen = 0;        /* 复检重新武装：避免把吹风前的检测结果误判为复燃 */
                s_fire_cnt = 0;
                s_act_ph = 3;
                s_t0 = now;
            }
            break;

        case 3:                         /* 停风复检，复燃补吹 1 次 */
            s_leg_t0 = now;
            SampleFlame();
            if (now - s_t0 >= EXTINGUISH_RECHECK_MS) {
                if (s_fire_seen && s_retry < 1) {
                    s_retry++;
                    s_fire_seen = 0;
                    s_fire_cnt = 0;
                    Chassis_Stop();     /* 功率互斥：补吹前再次确认电机停转 */
                    Fan_On();
                    s_act_ph = 2;
                    s_t0 = now;
                    s_leg_t0 = now;
                } else {
                    s_act_ph = 4;
                }
            }
            break;

        default:                        /* 后置：P3 回朝南 + 排除法定色；W7 倒车回原位 */
            Fan_Off();
            if (IsFireAct(s_act)) { Fire_PointDone(); } /* 扫描结束即关窗：后续倒车/转向途中余火不再报警 */
            if (Buzzer_IsBusy()) { s_leg_t0 = now; return; }   /* 新规：蜂鸣器响完前保持停车，车不动 */
            if (s_act == ACT_FIRE3) {
                Decide();               /* P3 保持朝东直行：只锁定目标球色，不转向 */
            } else if (s_act == ACT_FIRE1) {
                /* W7 检测完：倒车 W7_ADV_MM(10cm) 退回 W7 原位，再继续 W7->W8 */
                if (s_pre == 2) { s_leg_t0 = now; Motion_MoveMM(-W7_ADV_MM, 0, 0); s_pre = 3; return; }
                if (s_pre == 3) { if (!Motion_IsDone()) { return; } }
            }
            ActDone();
            break;
        }
        break;

    default:
        ActDone();
        break;
    }
}

/* ---------- 腿推进 ---------- */
static void StartLeg(void)
{
    const Leg_t *leg = &s_tab[s_idx];
    s_leg_t0 = HAL_GetTick();
    s_leg_t0_valid = 1;

    if (leg->turn != 0) {
        if (((s_tab == s_branchA) || (s_tab == s_branchB)) &&
            (s_idx == 0U) && (leg->turn > 0)) {
            /* B 区投球后第一次左转：左轮不动，右轮驱动绕左轮转，不原地转 */
            Motion_TurnPivotLeft90();
        } else if ((s_tab == s_main) && (s_idx == 4U) && (leg->turn > 0)) {
            /* W3 倒车后 W4->W5 左转：单独用 W4_W5_TURN_LEFT_COUNTS 标定，不影响其他左转 */
            Motion_Turn90Counts(leg->turn, W4_W5_TURN_LEFT_COUNTS);
        } else {
            Motion_Turn90(leg->turn);
        }
        s_phase = 0;
    } else if (leg->move_mm != 0) {
        Motion_MoveMM(leg->move_mm, leg->flags, leg->sonar_mm);
        s_phase = 1;
    } else if (leg->act != ACT_NONE) {
        StartAct(leg->act);
        s_phase = 2;
    } else {
        s_idx++;
        NextLeg();
    }
}

static void NextLeg(void)
{
    if (s_idx >= s_tab_len) {
        if (s_tab == s_main) {
            if (s_branch_b) {
                s_tab = s_branchB;
                s_tab_len = (uint8_t)(sizeof(s_branchB) / sizeof(s_branchB[0]));
            } else {
                s_tab = s_branchA;
                s_tab_len = (uint8_t)(sizeof(s_branchA) / sizeof(s_branchA[0]));
            }
            s_idx = 0;
            Debug_Printf("[ROUTE] branch %c\r\n", s_branch_b ? 'B' : 'A');
        } else {
            s_done = 1;
            return;
        }
    }
    StartLeg();
}

/* ---------- 对外接口 ---------- */
void Route_Start(void)
{
    Turret_Reset();                 /* 清空三孔颜色，转盘回中位，出球舵机收回 */
    s_tab = s_main;
    s_tab_len = (uint8_t)(sizeof(s_main) / sizeof(s_main[0]));
    s_idx = 0;
    s_phase = 0;
    s_done = 0;
    s_p1 = s_p2 = s_p3 = 0;
    s_p4_lit = 0;
    s_p4_seen = 0;
    s_p5_seen = 0;
    s_ball_picked = '-';
    s_ball_target = '-';
    s_branch_b = 0;
    s_act = ACT_NONE;
    s_p3_alarm_done = 0;
    s_mf_active = 0;
    s_mf_phase = 0;
    s_mf_retry = 0;
    s_mf_fire_cnt = 0;
    s_mf_fire_seen = 0;
    s_mf_do_alarm = 0;
    s_mf_guard = 0;
    s_mf_clear_cnt = 0;
    s_leg_t0_valid = 0;
    Debug_Printf("[ROUTE] start W0 -> W14\r\n");
    StartLeg();
}

void Route_Update20ms(void)
{
    uint32_t now = HAL_GetTick();

    if (s_done) {
        return;
    }

    Motion_Update20ms();
    Turret_Update20ms();            /* 转盘/出球状态机推进 */

    if (s_mf_active != 0U) {
        MovingFireUpdate(now);      /* W12~W14 运动中发现火：停车报警灭火并续走 */
        return;
    }
    MovingFireWatch(now);
    if (s_mf_active != 0U) {
        return;                     /* 本周期刚触发停车灭火，暂停航线推进 */
    }

    /* 单步超时保护（转/走/动作共用） */
    if (s_leg_t0_valid && (now - s_leg_t0 > ROUTE_STEP_TIMEOUT_MS)) {
        Debug_Printf("[ROUTE] LEG_TIMEOUT idx=%d phase=%d act=%d aph=%d\r\n",
                     (int)s_idx, (int)s_phase, (int)s_act, (int)s_act_ph);
        Fault_Enter("LEG_TIMEOUT");
        return;
    }

    switch (s_phase) {
    case 0:                             /* 等转完 */
        if (Motion_IsDone()) {
            const Leg_t *leg = &s_tab[s_idx];
            if (leg->move_mm != 0) {
                Motion_MoveMM(leg->move_mm, leg->flags, leg->sonar_mm);
                s_phase = 1;
            } else if (leg->act != ACT_NONE) {
                StartAct(leg->act);
                s_phase = 2;
            } else {
                s_idx++;
                NextLeg();
            }
        }
        break;

    case 1:                             /* 等走完 */
        if (Motion_IsDone()) {
            const Leg_t *leg = &s_tab[s_idx];
            if (leg->act != ACT_NONE) {
                if ((leg->act == ACT_FIRE3) && (s_p3_alarm_done != 0U)) {
                    /* W12->W13 运动中已检测并报警灭过 P3：W13 不重复扫描报警，直接进入后续 */
                    Debug_Printf("[ROUTE] W13 skip rescan (P3 handled while moving)\r\n");
                    s_idx++;
                    NextLeg();
                } else {
                    StartAct(leg->act);
                    s_phase = 2;
                }
            } else {
                s_idx++;
                NextLeg();
            }
        }
        break;

    case 2:                             /* 到点动作 */
        UpdateAct();
        break;

    default:
        break;
    }
}

uint8_t Route_IsDone(void)
{
    return s_done;
}

void Route_Abort(void)
{
    Fan_Off();
    Turret_Abort();                 /* 出球舵机立即收回，转盘缓慢回中位 */
    Motion_Abort();
    s_mf_active = 0;
    s_mf_guard = 0;
    s_mf_clear_cnt = 0;
    s_done = 1;
}

char Route_GetTargetBall(void)
{
    return s_ball_target;
}

char Route_GetPickedBall(void)
{
    return s_ball_picked;
}

/* OLED 显示用：bit0=P1, bit1=P2, bit2=P3, bit3=P4, bit4=P5，1=已检测到火源 */
uint8_t Route_GetFirePointMask(void)
{
    uint8_t m = 0;
    if (s_p1) { m |= 0x01U; }
    if (s_p2) { m |= 0x02U; }
    if (s_p3) { m |= 0x04U; }
    if (s_p4_seen) { m |= 0x08U; }
    if (s_p5_seen) { m |= 0x10U; }
    return m;
}
