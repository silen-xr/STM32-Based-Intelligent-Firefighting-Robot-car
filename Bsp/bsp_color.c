/**
 * bsp_color.c - TCS34725 颜色传感器
 * 寄存器访问需带 COMMAND 位(0x80)；块读用 0xA0(自动增量)
 * 初始化：上电(PON) -> 开 RGBC(AEN) -> 积分时间 0xD6(154ms) -> 增益 4x
 */
#include "bsp_color.h"
#include "i2c.h"
#include "bsp_delay.h"

#define COLOR_ADDR   (0x29 << 1)

#define REG_ENABLE   0x00
#define REG_ATIME    0x01
#define REG_CONTROL  0x0F
#define REG_ID       0x12
#define REG_CDATAL   0x14

static void WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t cmd = (uint8_t)(0x80 | reg);
    HAL_I2C_Mem_Write(&hi2c1, COLOR_ADDR, cmd, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

uint8_t Color_Init(void)
{
    uint8_t id = 0;
    uint8_t cmd;

    if (HAL_I2C_IsDeviceReady(&hi2c1, COLOR_ADDR, 3, 100) != HAL_OK) {
        return 1;                       /* 器件无应答 */
    }

    WriteReg(REG_ENABLE, 0x01);         /* PON 上电 */
    DelayUs(3000);
    WriteReg(REG_ENABLE, 0x03);         /* PON + AEN 开 RGBC */
    WriteReg(REG_ATIME, 0xD6);          /* 积分 154ms */
    WriteReg(REG_CONTROL, 0x01);        /* 增益 4x */

    cmd = (uint8_t)(0x80 | REG_ID);
    HAL_I2C_Mem_Read(&hi2c1, COLOR_ADDR, cmd, I2C_MEMADD_SIZE_8BIT, &id, 1, 100);
    /* TCS34725=0x44 / TCS34727=0x4D，只要不是 0x00/0xFF 就认 */
    if (id == 0x00 || id == 0xFF) {
        return 2;
    }
    return 0;
}

uint8_t Color_Read(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c)
{
    uint8_t buf[8];
    uint8_t cmd = (uint8_t)(0xA0 | REG_CDATAL);   /* 块读 CDATAL..BDATAH */

    if (HAL_I2C_Mem_Read(&hi2c1, COLOR_ADDR, cmd, I2C_MEMADD_SIZE_8BIT,
                         buf, 8, 100) != HAL_OK) {
        return 1;
    }
    if (c) { *c = (uint16_t)(buf[0] | (buf[1] << 8)); }
    if (r) { *r = (uint16_t)(buf[2] | (buf[3] << 8)); }
    if (g) { *g = (uint16_t)(buf[4] | (buf[5] << 8)); }
    if (b) { *b = (uint16_t)(buf[6] | (buf[7] << 8)); }
    return 0;
}

/* ================= 红/黄/蓝小球识别 ================= */
/* 按 R/G/B 各通道占总量的百分比判断，抗亮度/距离变化；
   占比阈值可按现场光照微调（返回字符见 bsp_color.h） */
#define COLOR_SUM_MIN     30U   /* r+g+b 太小视为无球/太暗 */
#define COLOR_RED_R_MIN   42U   /* 红球：R 占比%下限 */
#define COLOR_RED_G_MAX   32U   /* 红球：G 占比%上限（与黄球区分） */
#define COLOR_YEL_R_MIN   33U   /* 黄球：R 占比%下限 */
#define COLOR_YEL_G_MIN   28U   /* 黄球：G 占比%下限 */
#define COLOR_YEL_B_MAX   28U   /* 黄球：B 占比%上限 */
#define COLOR_BLU_B_MIN   33U   /* 蓝球：B 占比%下限 */

char Color_Classify(uint16_t r, uint16_t g, uint16_t b)
{
    uint32_t sum = (uint32_t)r + (uint32_t)g + (uint32_t)b;
    uint32_t rp, gp, bp;

    if (sum < COLOR_SUM_MIN) {
        return '-';                          /* 太暗/无球 */
    }
    rp = (uint32_t)r * 100U / sum;
    gp = (uint32_t)g * 100U / sum;
    bp = (uint32_t)b * 100U / sum;

    if (bp >= COLOR_BLU_B_MIN && bp >= rp && bp >= gp) {
        return 'B';                          /* 蓝占比最高 */
    }
    if (rp >= COLOR_RED_R_MIN && gp <= COLOR_RED_G_MAX) {
        return 'R';                          /* 红高、绿低 */
    }
    if (rp >= COLOR_YEL_R_MIN && gp >= COLOR_YEL_G_MIN && bp <= COLOR_YEL_B_MAX) {
        return 'Y';                          /* 红绿都高、蓝低 = 黄 */
    }
    return '-';
}
