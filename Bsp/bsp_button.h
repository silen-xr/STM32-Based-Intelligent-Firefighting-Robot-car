/**
 * bsp_button.h - 启动按钮 PA12（内部上拉，按下为低）
 * 去抖 + 短按/长按事件，非阻塞
 */
#ifndef BSP_BUTTON_H
#define BSP_BUTTON_H

#include "stm32f1xx_hal.h"

typedef enum {
    BTN_EVT_NONE = 0,
    BTN_EVT_SHORT,      /* 按下<500ms 松开 */
    BTN_EVT_LONG        /* 按住≥500ms 触发一次 */
} BtnEvent_t;

void       Button_Init(void);
void       Button_Poll(void);        /* 周期调用（建议 20ms 档） */
BtnEvent_t Button_GetEvent(void);    /* 读取并清零事件 */
uint8_t    Button_IsPressed(void);   /* 当前去抖后的电平，1=按下 */

#endif /* BSP_BUTTON_H */
