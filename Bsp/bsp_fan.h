/**
 * bsp_fan.h - 灭火风机开关 PA5（高电平开，AO3400A 低边开关）
 * 注意：PA5 复位期间浮空，栅极若无 10k 下拉，上电瞬间风机可能自转，
 *       因此 App_Init 第一件事就是 Fan_Init()+Fan_Off()。
 */
#ifndef BSP_FAN_H
#define BSP_FAN_H

#include "stm32f1xx_hal.h"

void Fan_Init(void);   /* 配置后立即拉低 */
void Fan_On(void);
void Fan_Off(void);
uint8_t Fan_IsOn(void); /* 查询风机开关状态（功率互锁用） */

#endif /* BSP_FAN_H */
