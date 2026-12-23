/**
 * app_debug.c - 调试串口输出（USART1 115200 8N1）
 * printf 重定向到 UART（阻塞发送，仅限主循环）
 */
#include "app_debug.h"
#include "usart.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "app_state.h"
#include "app_chassis.h"
#include "app_line.h"
#include "app_fire.h"
#include "app_config.h"
#include "bsp_track.h"
#include "bsp_flame.h"
#include "bsp_vbat.h"
#include "bsp_color.h"

/* Keil MicroLIB 串口重定向 */
int fputc(int ch, FILE *f)
{
    (void)f;
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 5);
    return ch;
}

void Debug_Init(void)
{
    Debug_Printf("\r\n[BOOT] Firefightingcar module1\r\n");
}

void Debug_Printf(const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsprintf(buf, fmt, ap);
    va_end(ap);
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)strlen(buf), 200);
}

void Debug_PrintStatus(void)
{
    /* 浮点 ×10 转整数打印，避免 printf 浮点兼容问题 */
    Debug_Printf("[%s]%s err=%d spd=%d/%d sonar=%d trk=0x%02X flm=0x%02X fire=%d vbat=%d\r\n",
                 State_Name(State_Get()),
                 Line_IsAvoiding() ? " AV" : "",
                 (int)(Track_GetError() * 10.0f),
                 Chassis_GetSpeedL(), Chassis_GetSpeedR(),
                 (int)(Line_GetSonarCM() * 10.0f),
                 Track_GetMask(),
                 Flame_GetMask(),
                 Fire_IsFire(),
                 (int)(Vbat_GetVoltage() * 10.0f));

    if (State_Get() == ST_IDLE) {
        /* 待机：颜色原始值 + 红/黄/蓝小球识别结果，方便验 TCS34725 / 调识别 */
        uint16_t r, g, b, c;
        if (Color_Read(&r, &g, &b, &c) == 0) {
            Debug_Printf("[COLOR] r=%d g=%d b=%d c=%d ball=%c\r\n",
                         r, g, b, c, Color_Classify(r, g, b));
        } else {
            Debug_Printf("[COLOR] read fail\r\n");
        }
    }
}
