/**
 * bsp_buzzer.h - 有源蜂鸣器 PA15（高电平响）
 * 注意：必须用有源蜂鸣器，PA15 只能 GPIO 翻转，无 PWM
 */
#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include "stm32f1xx_hal.h"

void Buzzer_Init(void);
void Buzzer_On(void);            /* 持续响（自检用），记得配对 Off */
void Buzzer_Off(void);
void Buzzer_Beep(uint16_t on_ms, uint16_t off_ms, uint8_t repeat);  /* 非阻塞鸣叫序列 */
void Buzzer_Poll(void);          /* 非阻塞序列调度，主循环周期调用 */
uint8_t Buzzer_IsBusy(void);     /* 1 = 鸣叫序列仍在进行 */

#endif /* BSP_BUZZER_H */
