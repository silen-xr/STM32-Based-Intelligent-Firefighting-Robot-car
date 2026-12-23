/**
 * bsp_led.h - 状态灯 PC13（低电平亮，≤3mA，不可 PWM）
 */
#ifndef BSP_LED_H
#define BSP_LED_H

#include "stm32f1xx_hal.h"

void LED_Init(void);
void LED_On(void);
void LED_Off(void);
void LED_Toggle(void);
void LED_SetBlink(uint16_t period_ms);  /* 全周期毫秒，0=停止闪烁并熄灭 */
void LED_Poll(void);                    /* 非阻塞闪烁，主循环周期调用 */

#endif /* BSP_LED_H */
