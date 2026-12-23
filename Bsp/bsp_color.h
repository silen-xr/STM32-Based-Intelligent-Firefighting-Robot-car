/**
 * bsp_color.h - TCS34725 颜色传感器（I2C1，地址 0x29）
 */
#ifndef BSP_COLOR_H
#define BSP_COLOR_H

#include "stm32f1xx_hal.h"

uint8_t Color_Init(void);   /* 返回 0 = 器件应答正常 */
uint8_t Color_Read(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c);
                            /* 返回 0 = 读取成功；c = 清通道(亮度) */
char    Color_Classify(uint16_t r, uint16_t g, uint16_t b);
                            /* 小球识别：'R'红 'Y'黄 'B'蓝 '-'无球/未知 */

#endif /* BSP_COLOR_H */
