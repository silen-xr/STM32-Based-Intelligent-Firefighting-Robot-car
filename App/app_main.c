/**
 * app_main.c - 开机自检 + 主循环调度
 *
 * 上电流程：
 *   1. 全部外设初始化（Fan 第一时间关断防自转）
 *   2. 自检 3 秒：蜂鸣器响 + OLED 显示"青岛大学"（风机不参与自检）
 *   3. 自检结束 -> OLED 待机界面 -> 等待按键启动
 *   4. 按键 -> RUN：五路 PID 循迹 + 超声波避障
 *
 * 调度（HAL_GetTick 差值，禁止 HAL_Delay 阻塞主循环）：
 *   20ms  : 按键/蜂鸣/LED 轮询 + 状态机 + 速度环
 *   100ms : 超声波采样（阻塞≤30ms，不能进 20ms 环）
 *   500ms : OLED 刷新 + 串口状态打印
 */
#include "app_main.h"
#include "main.h"
#include "app_config.h"
#include "app_state.h"
#include "app_chassis.h"
#include "app_line.h"
#include "app_route.h"
#include "app_fire.h"
#include "app_turret.h"
#include "app_debug.h"
#include "bsp_delay.h"
#include "bsp_led.h"
#include "bsp_buzzer.h"
#include "bsp_button.h"
#include "bsp_fan.h"
#include "bsp_motor.h"
#include "bsp_track.h"
#include "bsp_sonar.h"
#include "bsp_flame.h"
#include "bsp_vbat.h"
#include "bsp_color.h"
#include "bsp_servo.h"
#include "bsp_oled.h"
#include "bsp_oled_font.h"

static uint32_t s_t20 = 0, s_t100 = 0, s_t500 = 0;
static float    s_vbat = 0.0f;
static uint8_t  s_color_ok = 0;        /* 颜色传感器初始化成功标志 */
static char     s_idle_color = '-';    /* 待机界面当前显示的颜色识别结果 */

/* 诊断开关：0 = 正常待机四行界面（正式使用）；1 = 待机三色校准界面：显示 RGBC 原始值 + BALL/COLOR 识别结果 */
#define COLOR_DEBUG_RAW_OLED 0

/* ---------- 开机自检：蜂鸣器 1 秒 + OLED 显示 3 秒（风机已取消，不转） ---------- */
static void SelfTest_Boot(void)
{
    OLED_Clear();
    OLED_ShowHZ16Scale(0, 16, FONT_HZ_QINGDAO_DAXUE, 4, 2);   /* 32x32 放大，128x32 满宽居中 */
    OLED_Refresh();

    Buzzer_On();
    HAL_Delay(SELFTEST_BEEP_MS);      /* 蜂鸣器只响 1 秒 */
    Buzzer_Off();

    HAL_Delay(SELFTEST_MS - SELFTEST_BEEP_MS);   /* OLED 继续显示满 3 秒 */
}

/* ---------- 待机界面 ---------- */
static char Color_ReadChar(void)
{
    uint16_t r = 0, g = 0, b = 0, c = 0;
    if (s_color_ok == 0U) {
        return '-';
    }
    if (Color_Read(&r, &g, &b, &c) != 0) {
        return '-';
    }
    return Color_Classify(r, g, b);
}

static void OLED_ShowIdle(void)
{
#if COLOR_DEBUG_RAW_OLED
    (void)s_idle_color;      /* 诊断模式保留变量避免未用告警 */
    uint16_t r = 0, g = 0, b = 0, c = 0;
    char col = '-';

    OLED_Clear();
    if (Color_Read(&r, &g, &b, &c) == 0) {
        if (s_color_ok != 0U) {
            col = Color_Classify(r, g, b);
        }
        OLED_Printf(0, 0, "R%05u G%05u", (unsigned int)r, (unsigned int)g);
        OLED_Printf(0, 16, "B%05u C%05u", (unsigned int)b, (unsigned int)c);
        OLED_Printf(0, 32, "BALL:%c", col);
        OLED_ShowString(32, 48, "COLOR:");
        if (col == 'R') {
            OLED_ShowHZ16(80, 48, &FONT_HZ_COLOR_RYB[0], 1);
        } else if (col == 'B') {
            OLED_ShowHZ16(80, 48, &FONT_HZ_COLOR_RYB[1], 1);
        } else if (col == 'Y') {
            OLED_ShowHZ16(80, 48, &FONT_HZ_COLOR_RYB[2], 1);
        } else {
            OLED_ShowString(80, 48, "--");
        }
    } else {
        OLED_ShowString(0, 0, "COLOR READ FAIL");
    }
    OLED_Refresh();
#else
    OLED_Clear();
    OLED_ShowHZ16(32, 0, FONT_HZ_QINGDAO_DAXUE, 4);
    OLED_ShowString(0, 16, "FireCar Ready");
    OLED_ShowString(0, 32, "Press KEY to go");

    /* 第 4 行：待机时实时显示颜色识别结果 红 / 蓝 / 黄 */
    OLED_ShowString(32, 48, "COLOR:");
    if (s_idle_color == 'R') {
        OLED_ShowHZ16(80, 48, &FONT_HZ_COLOR_RYB[0], 1);   /* 红 */
    } else if (s_idle_color == 'B') {
        OLED_ShowHZ16(80, 48, &FONT_HZ_COLOR_RYB[1], 1);   /* 蓝 */
    } else if (s_idle_color == 'Y') {
        OLED_ShowHZ16(80, 48, &FONT_HZ_COLOR_RYB[2], 1);   /* 黄 */
    } else {
        OLED_ShowString(80, 48, "--");
    }
    OLED_Refresh();
#endif
}

/* 待机颜色实时刷新：跟随 100ms 感知环读取（TCS34725 积分时间为 154ms） */
static void IdleColor_Update(void)
{
    if (State_Get() != ST_IDLE) {
        return;
    }
#if COLOR_DEBUG_RAW_OLED
    OLED_ShowIdle();         /* 诊断模式：100ms 刷新原始 RGBC */
    return;
#else
    {
        char col = Color_ReadChar();
        if (col != s_idle_color) {
            s_idle_color = col;
            OLED_ShowIdle();
        }
    }
#endif
}

/* ---------- 运行界面（按下启动按钮后 4 行显示，500ms 刷新） ---------- */
static void OLED_RaceScreen(void)
{
    uint16_t r = 0, g = 0, b = 0, c = 0;
    uint8_t mask = Route_GetFirePointMask();
    static const char * const names[5] = { "P1", "P2", "P3", "P4", "P5" };
    char fireTxt[20];
    uint8_t i, n = 0, p = 0;

    OLED_Clear();
    /* 第 1 行：青岛大学校赛 */
    OLED_ShowHZ16(16, 0, FONT_HZ_QINGDAO_XIAOSAI, 6);

    /* 第 2 行：已检测到火源的点位（P1~P4，正中间为 P5） */
    fireTxt[p++] = 'F';
    fireTxt[p++] = ':';
    for (i = 0; i < 5; i++) {
        if ((mask & (1U << i)) != 0U) {
            if (n > 0U) { fireTxt[p++] = ' '; }
            fireTxt[p++] = names[i][0];
            fireTxt[p++] = names[i][1];
            n++;
        }
    }
    if (n == 0U) {
        fireTxt[p++] = '-';
        fireTxt[p++] = '-';
    }
    fireTxt[p] = '\0';
    OLED_ShowString(0, 16, fireTxt);

    /* 第 3 行：颜色传感器原始返回数据 R/G/B（4 位十六进制） */
    if (Color_Read(&r, &g, &b, &c) == 0) {
        OLED_Printf(0, 32, "R%04XG%04XB%04X", (unsigned int)r, (unsigned int)g, (unsigned int)b);
    } else {
        OLED_ShowString(0, 32, "COLOR ERR");
    }

    /* 第 4 行：名字很好听 */
    OLED_ShowHZ16(24, 48, FONT_HZ_NAME_HAOTING, 5);
    OLED_Refresh();
}

/* ---------- 舵机调试：出球舵机在回收位与击打位之间循环，转盘保持在初始位置 ---------- */
#if SERVO_BOOT_TEST
static void Servo_BootTest(void)
{
    Debug_Printf("[SERVO] boot debug cycle: CH2 rest=%d strike=%d\r\n",
                 (int)THROW_REST_US, (int)THROW_STRIKE_US);

    /* 转盘固定回初始位置，不参与循环 */
    Servo_JumpTo(SERVO_CH1, TURRET_HOME_US);

    while (1) {
        Servo_JumpTo(SERVO_CH2, THROW_REST_US);       /* 初始回收位 */
        Debug_Printf("[SERVO] CH2 rest=%dus\r\n", (int)THROW_REST_US);
        HAL_Delay(300U);

        Servo_JumpTo(SERVO_CH2, THROW_STRIKE_US);     /* 最终击打目标位 */
        Debug_Printf("[SERVO] CH2 strike=%dus\r\n", (int)THROW_STRIKE_US);
        HAL_Delay(300U);
    }
}
#endif

void App_Init(void)
{
    Delay_Init();

    /* PA5 复位期间浮空，第一时间关风机 */
    Fan_Init();
    Fan_Off();

    LED_Init();
    Buzzer_Init();
    Button_Init();
    OLED_Init();

    Chassis_Init();     /* 含 Motor_Init + Encoder_Init */
    Track_Init();
    Sonar_Init();
    Flame_Init();
    Vbat_Init();        /* 含 ADC 上电校准 */
    Fire_Init();
    s_color_ok = (Color_Init() == 0) ? 1U : 0U;
    if (s_color_ok == 0U) {
        Debug_Printf("[INIT] color sensor not found (skip)\r\n");
    }

    Servo_Init();       /* 启动 TIM1_CH1(PA8 转盘)/TIM1_CH4(PA11 出球) 50Hz PWM；TURRET_ENABLE=0 时不输出 */
    Turret_Init();      /* 转盘回中位，出球舵机收到下方安全位（禁用时只同步软件位置） */
#if TURRET_ENABLE
    Debug_Printf("[INIT] servo/turret enabled\r\n");
#else
    Debug_Printf("[INIT] servo/turret disabled (TURRET_ENABLE=0)\r\n");
#endif

    Line_Init();
    State_Init();
    Debug_Init();

    /* ---- 开机自检 3 秒 ---- */
    SelfTest_Boot();

#if SERVO_BOOT_TEST
    Servo_BootTest();
#endif

#if FAN_BOOT_TEST_MS > 0
    {
        uint32_t i;
        Fan_On();
        Debug_Printf("[FAN] boot test ON %dms pin=%d CRL=0x%08X\r\n",
                     (int)FAN_BOOT_TEST_MS, (int)Fan_IsOn(), (unsigned int)GPIOA->CRL);
        for (i = 0U; i < ((uint32_t)FAN_BOOT_TEST_MS / 1000U); i++) {
            Debug_Printf("[FAN] test %lu/%lu pin=%d\r\n",
                         (unsigned long)(i + 1U),
                         (unsigned long)((uint32_t)FAN_BOOT_TEST_MS / 1000U),
                         (int)Fan_IsOn());
            HAL_Delay(1000U);
        }
        Fan_Off();
        Debug_Printf("[FAN] boot test OFF pin=%d\r\n", (int)Fan_IsOn());
    }
#endif
    if (s_color_ok != 0U) {
        if (Color_CalibrateAmbient() == 0U) {
            uint16_t wr = 0, wg = 0, wb = 0, ar = 0, ag = 0, ab = 0, ac = 0;
            Color_GetWhiteBalance(&wr, &wg, &wb);
            Color_GetAmbient(&ar, &ag, &ab, &ac);
            Debug_Printf("[COLOR] air=%d/%d/%d c=%d wb=%d/%d/%d\r\n",
                         (int)ar, (int)ag, (int)ab, (int)ac,
                         (int)wr, (int)wg, (int)wb);
        } else {
            Debug_Printf("[COLOR] air calib fail (use default wb)\r\n");
        }
    }
    s_idle_color = Color_ReadChar();     /* 上电先读一次，待机第 4 行直接显示当前颜色 */
    State_AutoStart();                  /* AUTO_START=1：自检结束直接进 RUN */
    if (State_Get() == ST_IDLE) {
        OLED_ShowIdle();
    } else {
        OLED_RaceScreen();
    }
    Debug_Printf("[INIT] self-test done, state=%s\r\n", State_Name(State_Get()));

    s_t20 = HAL_GetTick();
    s_t100 = s_t20;
    s_t500 = s_t20;
}

void App_Loop(void)
{
    uint32_t now = HAL_GetTick();

    if (now - s_t20 >= CTRL_PERIOD_MS) {
        s_t20 = now;
        Button_Poll();
        Fire_Poll20ms();         /* 火焰确认 + 不重复报警 */
        State_Update20ms();      /* 内含 Line_Update20ms / Route_Update20ms */
        Chassis_Update20ms();    /* 编码器 -> PI -> PWM */
#if TURRET_ENABLE
        /* 功率互斥硬门控：仅在风机停止且电机目标为 0 时推进舵机 */
        if (!Fan_IsOn() &&
            Chassis_GetTargetL() == 0 && Chassis_GetTargetR() == 0) {
            Servo_Poll20ms();    /* 两路舵机斜率限速 + 分时驱动（仅舵机启用时） */
        }
#endif
        Buzzer_Poll();
        LED_Poll();
    }

    if (now - s_t100 >= SENSE_PERIOD_MS) {
        s_t100 = now;
        Line_Poll100ms();        /* 超声波阻塞测量，只放这档 */
        IdleColor_Update();      /* 待机状态每 100ms 刷新颜色识别显示 */
    }

    if (now - s_t500 >= SLOW_PERIOD_MS) {
        static CarState_t lastState = ST_IDLE;
        CarState_t st = State_Get();
        s_t500 = now;
        s_vbat = Vbat_GetVoltage();
        if (s_vbat < VBAT_LOW_V) {
            Fault_Enter("LOW_BAT");
        }
        if (st == ST_IDLE) {
            /* 待机界面：颜色显示由 100ms 感知环实时刷新，这里只处理进入待机时的重绘 */
            if (lastState != ST_IDLE) {
                s_idle_color = Color_ReadChar();
                OLED_ShowIdle();
            }
        } else {
            /* 按下启动按钮后显示比赛 4 行界面 */
            OLED_RaceScreen();
        }
        lastState = st;
        Debug_PrintStatus();
    }
}
