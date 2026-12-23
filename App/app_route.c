/**
 * app_route.c - 比赛航线执行器：正交航点 W0~W16 + 分支 A/B
 *
 * 每条腿 = [转角 ±90/0] -> [走位 前进/倒车/原地] -> [到点动作]：
 *   W3        取球识色（停车等待 W3_BALL_PAUSE_MS 放球 -> TCS34725 -> Color_Classify）
 *   W7        朝北对 P1：向前 10cm(W7_ADV_MM) 检测并记录 p1，检测完倒车 10cm 回原位（不开风机）
 *   W11       中央 P5 检测+灭火（全航线唯一开风机的点位，不记录）
 *   W13 后置  排除法锁定目标球色，选分支 A（灭 P4）/ B（直返）
 *   W14       投球（SERVO2）
 *   W15c      分支 A：P4 检测（不记录、不开风机）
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
#include "app_line.h"
#include "app_state.h"
#include "app_debug.h"
#include "app_fire.h"
#include "bsp_flame.h"
#include "bsp_fan.h"
#include "bsp_buzzer.h"
#include "bsp_servo.h"
#include "bsp_color.h"
#include "stm32f1xx_hal.h"

/* ---------- 到点动作编码 ---------- */
#define ACT_NONE     0U
#define ACT_SCAN     1U    /* W3  取球识色 */
#define ACT_FIRE1    2U    /* W7  检测，记 p1（不开风机） */
#define ACT_FIRE2    3U    /* W9  检测，记 p2（不开风机） */
#define ACT_FIRE3    4U    /* W13 检测，记 p3 + 排除法（右转朝南扫射->左转回朝东）（不开风机） */
#define ACT_FIRE_NR  5U    /* W15c P4 检测，不记录（不开风机） */
#define ACT_THROW    6U    /* W14 投球 */
#define ACT_FINISH   7U    /* 终点 */
#define ACT_FIRE_P5  8U    /* W11 P5 检测+灭火（全航线唯一开风机点位），不记录 */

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
    {  0,  W1_DIST_MM,  0,              0,               ACT_NONE    }, /* W0->W1 朝西直行至 X=1900 */
    {  0,  W2_DIST_MM,  0,              0,               ACT_NONE    }, /* W1->W2 不转向，保持朝西直行 */
    {  0,  W3_DIST_MM,  W3_SONAR_STOP_MM, 0,               ACT_SCAN   }, /* W2->W3 不转向，继续朝西直行（不启用循迹纠偏），距西墙450 停稳取球识色 */
    {  0, -W4_DIST_MM,  0,              0,               ACT_NONE    }, /* W3->W4 倒车退 P1 隔板东侧 */
    { +1,  W5_DIST_MM,  0,              0,               ACT_NONE    }, /* W4->W5 左转朝南绕 P1 隔板端(900,900) */
    { -1,  W6_DIST_MM,  0,              0,               ACT_NONE    }, /* W5->W6 右转朝西 */
    { -1,  0,           0,              0,               ACT_FIRE1   }, /* W6->W7 右转朝北对 P1 */
    { +1,  W8_DIST_MM,  0,              0,               ACT_NONE    }, /* W7->W8 左转朝西至 X=300 */
    { +1,  W9_DIST_MM,  W9_SONAR_STOP_MM, MOT_FLAG_TRACK, ACT_FIRE2  }, /* W8->W9 左转朝南，距南墙300 对 P2 */
    { +1, W10_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_NONE    }, /* W9->W10 左转朝东沿 Y=300 */
    { +1, W11_DIST_MM, W11_SONAR_STOP_MM, MOT_FLAG_TRACK, ACT_FIRE_P5 }, /* W10->W11 左转朝北沿 X=1900 灭 P5（唯一开风机） */
    {  0,-W12_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_NONE    }, /* W11->W12 倒车回路口（启用循迹微纠） */
    { -1, W13_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_FIRE3   }, /* W12->W13 右转朝东沿 Y=300，P3+定色 */
    {  0, W14_DIST_MM,  0,              MOT_FLAG_TRACK,  ACT_THROW   }, /* W13->W14 东进右下角 B 区投球（沿 Y=300 虚线循迹微纠） */
};

/* ---------- 返程分支 A：P4 必燃（new.md §4.2） ---------- */
static const Leg_t s_branchA[] = {
    { +1, WA1_DIST_MM, 0, 0, ACT_NONE    },  /* W15a 左转朝北沿 X=3400 */
    { +1, WA2_DIST_MM, 0, 0, ACT_NONE    },  /* W15b 左转朝西 */
    { -1, WA3_DIST_MM, 0, 0, ACT_FIRE_NR },  /* W15c 右转朝北对 P4（检测，不开风机） */
    { +1, WA4_DIST_MM, 0, 0, ACT_NONE    },  /* W15d 左转朝西 */
    { -1, WA5_DIST_MM, 0, 0, ACT_NONE    },  /* W15e 右转朝北切 Y=1800 */
    { -1, WA6_DIST_MM, 0, 0, ACT_NONE    },  /* W15f 右转朝东至 X=3400 */
    { +1, WA7_DIST_MM, 0, 0, ACT_FINISH },  /* W16  左转朝北入终止框 */
};

/* ---------- 返程分支 B：P4 未燃（new.md §4.3） ---------- */
static const Leg_t s_branchB[] = {
    { +1, WB1_DIST_MM, 0, 0, ACT_FINISH },  /* W16 左转朝北直冲终止框 */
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
    /* 新规：蜂鸣器只在车停稳时响 —— 检测窗口推迟到 phase 0 所有前置走位/转向完成、停稳扫描时再打开 */
}

static void ActDone(void)
{
    if (IsFireAct(s_act)) {
        Fire_PointDone();           /* 关闭点位窗口：出点位后余火不再触发 */
    }
    Fan_Off();
    Servo_SweepStop(SERVO_CH1);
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
    else if (s_act == ACT_FIRE3) { s_p3 = hit; tag = '3'; }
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

static void UpdateAct(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_act) {

    /* ---- W3 取球识色 ---- */
    case ACT_SCAN: {
        uint16_t r, g, b, c;
        char col = '-';
        if (s_act_ph == 0) {            /* 先进标定区 A 停车等待放球 W3_BALL_PAUSE_MS */
            if (now - s_t0 < W3_BALL_PAUSE_MS) {
                s_leg_t0 = now;         /* 放球等待时间不计入单步超时 */
                break;
            }
            s_act_ph = 1;
        }
        if (Color_Read(&r, &g, &b, &c) == 0) {
            col = Color_Classify(r, g, b);
        }
        s_ball_picked = col;
        Debug_Printf("[ROUTE] W3 ball=%c\r\n", col);
#if SERVO2_ACTION_ENABLE
        Servo_SetUS(SERVO_CH2, SERVO2_POS_GRAB_US);
#endif
        ActDone();
        break;
    }

    /* ---- W14 投球 ---- */
    case ACT_THROW:
        if (s_act_ph == 0) {            /* 到 B 区投球位先停车暂停 W14_THROW_PAUSE_MS */
            if (now - s_t0 < W14_THROW_PAUSE_MS) {
                s_leg_t0 = now;         /* 暂停等待时间不计入单步超时 */
                break;
            }
            s_act_ph = 1;
        }
        /* 投球舵机先不动作（SERVO2_ACTION_ENABLE=0）；此处不响蜂鸣器，蜂鸣器只在火焰点位报警 */
#if SERVO2_ACTION_ENABLE
        Servo_SetUS(SERVO_CH2, SERVO2_POS_RELEASE_US);
#endif
        Debug_Printf("[ROUTE] W14 throw ball=%c (target=%c)\r\n",
                     s_ball_picked, s_ball_target);
        ActDone();
        break;

    /* ---- 检测 / 灭火（风机只在 P5 点位开启，其余点位仅检测记录） ---- */
    case ACT_FIRE1:
    case ACT_FIRE2:
    case ACT_FIRE3:
    case ACT_FIRE_NR:
    case ACT_FIRE_P5:
        switch (s_act_ph) {

        case 0:                         /* 前置：P3 先右转朝西；W7 先前探 10cm */
            if (s_act == ACT_FIRE3) {
                if (s_pre == 0) { Motion_Turn90(-1); s_pre = 1; return; }
                if (s_pre == 1) { if (!Motion_IsDone()) { return; } s_pre = 2; }
            } else if (s_act == ACT_FIRE1) {
                /* W7 转向朝北完成后：向前运动 W7_ADV_MM(10cm) 再检测火源 */
                if (s_pre == 0) { Motion_MoveMM(W7_ADV_MM, 0, 0); s_pre = 1; return; }
                if (s_pre == 1) { if (!Motion_IsDone()) { return; } s_pre = 2; }
            }
            Fire_PointBegin();          /* 车已停稳、开始扫描时才开点位窗口：蜂鸣器只在停车时响 */
            Servo_SweepStart(SERVO_CH1, SERVO_CENTER_US, SERVO1_SWEEP_AMPL_US,
                             SERVO1_SWEEP_HALF_MS);
            s_act_ph = 1;
            s_t0 = now;
            break;

        case 1:                         /* 扇区扫描采样 */
            SampleFlame();
            if (s_fire_seen) {
                RecordP(1);
                if (s_act == ACT_FIRE_NR) { s_p4_seen = 1; }
                if (s_act == ACT_FIRE_P5) {
                    s_p5_seen = 1;
                    Fan_On();           /* 仅 P5 开风机：停车状态开吹（先停后吹） */
                    s_act_ph = 2;
                    s_t0 = now;
                } else {
                    s_act_ph = 4;       /* 非 P5 点位：只记录，不吹 */
                }
            } else if (now - s_t0 >= FIRE_SCAN_MS) {
                RecordP(0);
                if (s_act == ACT_FIRE_NR && s_p4_lit != 0) {
                    /* 排除法已默认 P4 为火源：若传感器窗口内没确认到，也保证在 P4 报警一次 */
                    s_p4_seen = 1;
                    Buzzer_Beep(FIRE_ALARM_ON_MS, FIRE_ALARM_OFF_MS, FIRE_ALARM_BEEPS);
                    Debug_Printf("[FLAME] P4 assumed LIT -> alarm\r\n");
                }
                s_act_ph = 4;
            }
            break;

        case 2:                         /* 全开鼓风 + SERVO1 扫射 */
            if (now - s_t0 >= EXTINGUISH_BLOW_MS) {
                Fan_Off();
                s_act_ph = 3;
                s_t0 = now;
            }
            break;

        case 3:                         /* 停风复检，复燃补吹 1 次 */
            SampleFlame();
            if (now - s_t0 >= EXTINGUISH_RECHECK_MS) {
                if (s_fire_seen && s_retry < 1) {
                    s_retry++;
                    s_fire_seen = 0;
                    s_fire_cnt = 0;
                    Fan_On();
                    s_act_ph = 2;
                    s_t0 = now;
                } else {
                    s_act_ph = 4;
                }
            }
            break;

        default:                        /* 后置：P3 回朝南 + 排除法定色；W7 倒车回原位 */
            Servo_SweepStop(SERVO_CH1);
            Fan_Off();
            if (IsFireAct(s_act)) { Fire_PointDone(); } /* 扫描结束即关窗：后续倒车/转向途中余火不再报警 */
            if (Buzzer_IsBusy()) { return; }   /* 新规：蜂鸣器响完前保持停车，车不动 */
            if (s_act == ACT_FIRE3) {
                if (s_pre == 2) { Motion_Turn90(+1); s_pre = 3; return; }
                if (s_pre == 3) { if (!Motion_IsDone()) { return; } Decide(); }
            } else if (s_act == ACT_FIRE1) {
                /* W7 检测完：倒车 W7_ADV_MM(10cm) 退回 W7 原位，再继续 W7->W8 */
                if (s_pre == 2) { Motion_MoveMM(-W7_ADV_MM, 0, 0); s_pre = 3; return; }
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
        Motion_Turn90(leg->turn);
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
    Servo_Poll20ms();

    /* 单步超时保护（转/走/动作共用） */
    if (s_leg_t0_valid && (now - s_leg_t0 > ROUTE_STEP_TIMEOUT_MS)) {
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
                StartAct(leg->act);
                s_phase = 2;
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
    Servo_SweepStop(SERVO_CH1);
    Motion_Abort();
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
