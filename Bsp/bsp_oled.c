/**
 * bsp_oled.c - SSD1306 128x64 显存驱动（I2C, 页寻址写屏）
 * 显存 1KB，刷新一次 8 次 I2C 写，100kHz 约 9ms / 400kHz 约 2.5ms
 */
#include "bsp_oled.h"
#include "bsp_oled_font.h"
#include "i2c.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#define OLED_ADDR   (0x3C << 1)     /* HAL 地址左移一位 */
#define OLED_W      128
#define OLED_H      64

static uint8_t s_gram[8][128];      /* [page][col]，bit0 = 该页最上一行 */

static void WriteCmd(uint8_t cmd)
{
    HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, &cmd, 1, 100);
}

static void WriteData(const uint8_t *dat, uint16_t len)
{
    HAL_I2C_Mem_Write(&hi2c1, OLED_ADDR, 0x40, I2C_MEMADD_SIZE_8BIT,
                      (uint8_t *)dat, len, 100);
}

void OLED_Init(void)
{
    static const uint8_t init_seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02,             /* 页寻址模式 */
        0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40,
        0xA4, 0xA6, 0xAF
    };
    uint8_t i;
    for (i = 0; i < sizeof(init_seq); i++) {
        WriteCmd(init_seq[i]);
    }
    OLED_Clear();
    OLED_Refresh();
}

void OLED_Clear(void)
{
    memset(s_gram, 0, sizeof(s_gram));
}

void OLED_Refresh(void)
{
    uint8_t page;
    for (page = 0; page < 8; page++) {
        WriteCmd((uint8_t)(0xB0 + page));
        WriteCmd(0x00);
        WriteCmd(0x10);
        WriteData(s_gram[page], 128);
    }
}

void OLED_DisplayOn(void)
{
    WriteCmd(0xAF);
}

void OLED_DisplayOff(void)
{
    WriteCmd(0xAE);
}

void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t on)
{
    if (x >= OLED_W || y >= OLED_H) {
        return;
    }
    if (on) {
        s_gram[y / 8][x] |= (uint8_t)(1U << (y % 8));
    } else {
        s_gram[y / 8][x] &= (uint8_t)~(1U << (y % 8));
    }
}

void OLED_ShowChar(uint8_t x, uint8_t y, char c)
{
    uint8_t idx;
    uint8_t row, col;
    uint8_t b;

    if (c < 0x20 || c > 0x7E) {
        c = '?';
    }
    idx = (uint8_t)(c - 0x20);
    for (row = 0; row < FONT_ASCII_H; row++) {
        b = FONT_ASCII_8X16[idx][row];
        for (col = 0; col < FONT_ASCII_W; col++) {
            if ((b >> (7 - col)) & 1U) {
                OLED_DrawPoint((uint8_t)(x + col), (uint8_t)(y + row), 1);
            }
        }
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *s)
{
    while (*s) {
        if (x + FONT_ASCII_W > OLED_W) {
            break;
        }
        OLED_ShowChar(x, y, *s);
        x += FONT_ASCII_W;
        s++;
    }
}

void OLED_ShowNum(uint8_t x, uint8_t y, int32_t num, uint8_t len)
{
    char buf[12];
    uint8_t i;
    uint32_t n;
    uint8_t neg = 0;

    if (num < 0) {
        neg = 1;
        n = (uint32_t)(-num);
    } else {
        n = (uint32_t)num;
    }
    for (i = 0; i < len && i < sizeof(buf) - 1; i++) {
        buf[i] = ' ';
    }
    buf[i] = '\0';
    /* 从右往左填数字 */
    {
        uint8_t pos = i;
        do {
            if (pos == 0) {
                break;
            }
            pos--;
            buf[pos] = (char)('0' + (n % 10U));
            n /= 10U;
        } while (n != 0 && pos > 0);
        if (neg && pos > 0) {
            buf[pos - 1] = '-';
        }
    }
    OLED_ShowString(x, y, buf);
}

void OLED_ShowHZ16(uint8_t x, uint8_t y, const uint8_t (*bmp)[32], uint8_t count)
{
    uint8_t i, row, half, col;
    uint8_t b;

    for (i = 0; i < count; i++) {
        for (row = 0; row < 16; row++) {
            for (half = 0; half < 2; half++) {
                b = bmp[i][row * 2 + half];
                for (col = 0; col < 8; col++) {
                    if ((b >> (7 - col)) & 1U) {
                        OLED_DrawPoint((uint8_t)(x + i * 16 + half * 8 + col),
                                       (uint8_t)(y + row), 1);
                    }
                }
            }
        }
    }
}

void OLED_ShowHZ16Scale(uint8_t x, uint8_t y, const uint8_t (*bmp)[32], uint8_t count, uint8_t scale)
{
    uint8_t i, row, half, col, sx, sy;
    uint8_t b;
    uint16_t px, py;

    if (scale == 0U) {
        return;
    }
    for (i = 0; i < count; i++) {
        for (row = 0; row < 16; row++) {
            for (half = 0; half < 2; half++) {
                b = bmp[i][row * 2 + half];
                for (col = 0; col < 8; col++) {
                    if ((b >> (7 - col)) & 1U) {
                        px = (uint16_t)x + (uint16_t)i * 16U * scale
                             + ((uint16_t)half * 8U + col) * scale;
                        py = (uint16_t)y + (uint16_t)row * scale;
                        for (sy = 0; sy < scale; sy++) {
                            for (sx = 0; sx < scale; sx++) {
                                OLED_DrawPoint((uint8_t)(px + sx), (uint8_t)(py + sy), 1);
                            }
                        }
                    }
                }
            }
        }
    }
}

void OLED_Printf(uint8_t x, uint8_t y, const char *fmt, ...)
{
    char buf[32];
    va_list ap;
    va_start(ap, fmt);
    vsprintf(buf, fmt, ap);
    va_end(ap);
    OLED_ShowString(x, y, buf);
}
