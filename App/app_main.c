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
#include "bsp_oled.h"
#include "bsp_oled_font.h"

static uint32_t s_t20 = 0, s_t100 = 0, s_t500 = 0;
static float    s_vbat = 0.0f;

/* ---------- 开机自检：蜂鸣器 1 秒 + OLED 显示 3 秒（风机已取消，不转） ---------- */
static void SelfTest_Boot(void)
{
    OLED_Clear();
    OLED_ShowHZ16(32, 24, FONT_HZ_QINGDAO_DAXUE, 4);   /* 居中显示"青岛大学" */
    OLED_Refresh();

    Buzzer_On();
    HAL_Delay(SELFTEST_BEEP_MS);      /* 蜂鸣器只响 1 秒 */
    Buzzer_Off();

    HAL_Delay(SELFTEST_MS - SELFTEST_BEEP_MS);   /* OLED 继续显示满 3 秒 */
}

/* ---------- 待机界面 ---------- */
static void OLED_ShowIdle(void)
{
    OLED_Clear();
    OLED_ShowHZ16(32, 0, FONT_HZ_QINGDAO_DAXUE, 4);
    OLED_ShowString(0, 24, "FireCar Ready");
    OLED_ShowString(0, 40, "Press KEY to go");
    OLED_Refresh();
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
    if (Color_Init() != 0) {
        Debug_Printf("[INIT] color sensor not found (skip)\r\n");
    }

    Line_Init();
    State_Init();
    Debug_Init();

    /* ---- 开机自检 3 秒 ---- */
    SelfTest_Boot();

    OLED_ShowIdle();
    Debug_Printf("[INIT] self-test done, waiting for key...\r\n");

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
        State_Update20ms();      /* 内含 Line_Update20ms 速度指令 */
        Chassis_Update20ms();    /* 编码器 -> PI -> PWM */
        Buzzer_Poll();
        LED_Poll();
    }

    if (now - s_t100 >= SENSE_PERIOD_MS) {
        s_t100 = now;
        Line_Poll100ms();        /* 超声波阻塞测量，只放这档 */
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
            /* 启动按钮按下前保持待机界面，不覆盖 */
            if (lastState != ST_IDLE) {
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
