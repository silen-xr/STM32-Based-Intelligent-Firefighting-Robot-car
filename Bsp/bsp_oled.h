/**
 * bsp_oled.h - 0.96" OLED SSD1306 128x64（I2C1, 地址 0x3C, PB8=SCL PB9=SDA）
 * 显存式驱动：先画点/字符串到显存，再 OLED_Refresh() 一次性写屏
 */
#ifndef BSP_OLED_H
#define BSP_OLED_H

#include "stm32f1xx_hal.h"

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh(void);                                  /* 显存 -> 屏幕 */
void OLED_DisplayOn(void);
void OLED_DisplayOff(void);
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t on);    /* x:0~127 y:0~63 */
void OLED_ShowChar(uint8_t x, uint8_t y, char c);         /* ASCII 8x16 */
void OLED_ShowString(uint8_t x, uint8_t y, const char *s);
void OLED_ShowNum(uint8_t x, uint8_t y, int32_t num, uint8_t len);
void OLED_ShowHZ16(uint8_t x, uint8_t y, const uint8_t (*bmp)[32], uint8_t count);
void OLED_ShowHZ16Scale(uint8_t x, uint8_t y, const uint8_t (*bmp)[32], uint8_t count, uint8_t scale);
void OLED_Printf(uint8_t x, uint8_t y, const char *fmt, ...);

#endif /* BSP_OLED_H */
