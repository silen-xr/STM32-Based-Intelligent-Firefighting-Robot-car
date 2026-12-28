/**
 * bsp_color.c - TCS34725 颜色传感器
 * 寄存器访问需带 COMMAND 位(0x80)；块读用 0xA0(自动增量)
 * 初始化：上电(PON) -> 积分 154ms(0xC0) -> 增益 1x(防近距反射削顶) -> 开 RGBC(AEN)
 * 上电校准：Color_CalibrateAmbient() 记录空气底噪并计算软件白平衡增益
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

/* 软件白平衡增益（百分比，100=1.0x）与上电空气底噪 */
static uint16_t s_wb_r = 100U, s_wb_g = 100U, s_wb_b = 100U;
static uint16_t s_air_r = 0U, s_air_g = 0U, s_air_b = 0U, s_air_c = 0U;
static uint8_t  s_air_ok = 0U;

static void WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t cmd = (uint8_t)(0x80 | reg);
    HAL_I2C_Mem_Write(&hi2c1, COLOR_ADDR, cmd, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

uint8_t Color_Init(void)
{
    uint8_t id = 0;
    uint8_t cmd;

    s_wb_r = s_wb_g = s_wb_b = 100U;
    s_air_r = s_air_g = s_air_b = s_air_c = 0U;
    s_air_ok = 0U;

    if (HAL_I2C_IsDeviceReady(&hi2c1, COLOR_ADDR, 3, 100) != HAL_OK) {
        return 1;                       /* 器件无应答 */
    }

    WriteReg(REG_ENABLE, 0x01);         /* PON 上电 */
    DelayUs(3000);
    WriteReg(REG_ATIME, 0xC0);          /* 积分 154ms：(256-0xC0)*2.4ms */
    WriteReg(REG_CONTROL, 0x00);        /* 增益 1x，避免靠近灯/球时 R/G/B 削顶 */
    WriteReg(REG_ENABLE, 0x03);         /* PON + AEN 开 RGBC */

    cmd = (uint8_t)(0x80 | REG_ID);
    HAL_I2C_Mem_Read(&hi2c1, COLOR_ADDR, cmd, I2C_MEMADD_SIZE_8BIT, &id, 1, 100);
    /* TCS34725=0x44 / TCS34727=0x4D，只要不是 0x00/0xFF 就认 */
    if (id == 0x00 || id == 0xFF) {
        return 2;
    }
    return 0;
}

static uint8_t ReadReg8(uint8_t reg, uint8_t *val)
{
    uint8_t cmd = (uint8_t)(0x80U | reg);   /* COMMAND 位 + 寄存器地址 */
    if (HAL_I2C_Mem_Read(&hi2c1, COLOR_ADDR, cmd, I2C_MEMADD_SIZE_8BIT,
                         val, 1, 100) != HAL_OK) {
        return 1U;
    }
    return 0U;
}

uint8_t Color_Read(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c)
{
    uint8_t cL = 0, cH = 0, rL = 0, rH = 0, gL = 0, gH = 0, bL = 0, bH = 0;

    /* 逐通道单独读：先读低字节、立刻读高字节（TCS34725 高字节为锁存影子值）。
       之前 8 字节块读时 BDATAH 总是等于 BDATAL，B 变成 0xADAD/0x6E6E 等错误大值，
       直接导致所有颜色都被判成蓝。 */
    if (ReadReg8(0x14U, &cL) != 0U || ReadReg8(0x15U, &cH) != 0U) { return 1U; }
    if (ReadReg8(0x16U, &rL) != 0U || ReadReg8(0x17U, &rH) != 0U) { return 1U; }
    if (ReadReg8(0x18U, &gL) != 0U || ReadReg8(0x19U, &gH) != 0U) { return 1U; }
    if (ReadReg8(0x1AU, &bL) != 0U || ReadReg8(0x1BU, &bH) != 0U) { return 1U; }

    if (c) { *c = (uint16_t)(cL | ((uint16_t)cH << 8)); }
    if (r) { *r = (uint16_t)(rL | ((uint16_t)rH << 8)); }
    if (g) { *g = (uint16_t)(gL | ((uint16_t)gH << 8)); }
    if (b) { *b = (uint16_t)(bL | ((uint16_t)bH << 8)); }
    return 0U;
}

static uint32_t ClampWbGain(uint32_t g)
{
    if (g < 80U)  { return 80U; }
    if (g > 125U) { return 125U; }
    return g;
}

/* 上电时保持颜色传感器槽内无球：记录空气底噪 + 计算软件白平衡增益 */
uint8_t Color_CalibrateAmbient(void)
{
    uint16_t r = 0, g = 0, b = 0, c = 0;
    uint32_t sr = 0, sg = 0, sb = 0, sc = 0;
    uint32_t target, gr, gg, gb;
    uint8_t i;

    HAL_Delay(170U);                    /* 丢弃位置切换瞬间的旧积分值 */
    for (i = 0U; i < 2U; i++) {
        HAL_Delay(170U);
        if (Color_Read(&r, &g, &b, &c) != 0U) {
            return 1U;
        }
        sr += r; sg += g; sb += b; sc += c;
    }
    s_air_r = (uint16_t)(sr / 2U);
    s_air_g = (uint16_t)(sg / 2U);
    s_air_b = (uint16_t)(sb / 2U);
    s_air_c = (uint16_t)(sc / 2U);
    s_air_ok = 1U;
    s_wb_r = s_wb_g = s_wb_b = 100U;

    target = ((uint32_t)s_air_r + s_air_g + s_air_b) / 3U;
    if ((s_air_r >= 5U) && (s_air_g >= 5U) && (s_air_b >= 5U) && (target >= 10U)) {
        gr = (target * 100U) / (uint32_t)s_air_r;
        gg = (target * 100U) / (uint32_t)s_air_g;
        gb = (target * 100U) / (uint32_t)s_air_b;
        s_wb_r = (uint16_t)ClampWbGain(gr);
        s_wb_g = (uint16_t)ClampWbGain(gg);
        s_wb_b = (uint16_t)ClampWbGain(gb);
    }
    return 0U;
}

void Color_GetWhiteBalance(uint16_t *wr, uint16_t *wg, uint16_t *wb)
{
    if (wr) { *wr = s_wb_r; }
    if (wg) { *wg = s_wb_g; }
    if (wb) { *wb = s_wb_b; }
}

void Color_GetAmbient(uint16_t *ar, uint16_t *ag, uint16_t *ab, uint16_t *ac)
{
    if (ar) { *ar = s_air_r; }
    if (ag) { *ag = s_air_g; }
    if (ab) { *ab = s_air_b; }
    if (ac) { *ac = s_air_c; }
}

/* ================= 红/黄/蓝小球识别（按实拍 红123/100/77、黄435/385/173、蓝75/116/111、空气129/169/114 校准） ================= */
/* 仅拒判非常接近上电空气底噪的样本；颜色球本身亮度可能低于白色背景，不能再用旧的宽底噪门控误杀红/蓝球 */
#define COLOR_SUM_MIN     30U   /* r+g+b 太小视为无球/太暗 */
#define COLOR_RED_R_MIN   38U   /* 红球：R 占比%下限（白平衡后红球约 43%） */
#define COLOR_RED_RG_DIFF 7U    /* 红球：R 占比至少比 G 高 7 个百分点 */
#define COLOR_RED_RB_DIFF 4U    /* 红球：R 占比至少比 B 高 4 个百分点 */
#define COLOR_YEL_R_MIN   36U   /* 黄球：R 占比%下限（白平衡后约 47%） */
#define COLOR_YEL_G_MIN   27U   /* 黄球：G 占比%下限（白平衡后约 32%） */
#define COLOR_YEL_B_MAX   24U   /* 黄球：B 占比%上限（白平衡后约 21%；红球约 30%、空气约 33%） */
#define COLOR_BLU_B_MIN   38U   /* 蓝球：B 占比%下限（白平衡后蓝球约 43%，空气 33%） */
#define COLOR_BLU_MARGIN  6U    /* 蓝球：B 至少比 R/G 高出的百分点 */

static uint32_t AbsDiffU16(uint16_t a, uint16_t b)
{
    return (a >= b) ? (uint32_t)(a - b) : (uint32_t)(b - a);
}

char Color_Classify(uint16_t r, uint16_t g, uint16_t b)
{
    uint32_t rr, gg, bb, sum, rp, gp, bp;
    uint32_t diff, base_sum, gate;

    /* RGB 任一通道削顶：比例已失真，宁可判无球也不能误判蓝 */
    if ((r >= 64000U) || (g >= 64000U) || (b >= 64000U)) {
        return '-';
    }

    /* 仅拒绝非常接近上电空气底噪的样本（旧门限会误杀红球/蓝球，实拍红球与空气差值仅 112） */
    if (s_air_ok != 0U) {
        diff = AbsDiffU16(r, s_air_r) + AbsDiffU16(g, s_air_g) + AbsDiffU16(b, s_air_b);
        base_sum = (uint32_t)s_air_r + (uint32_t)s_air_g + (uint32_t)s_air_b;
        gate = 15U + base_sum / 30U;
        if (diff < gate) {
            return '-';
        }
    }

    rr = (uint32_t)r * (uint32_t)s_wb_r / 100U;
    gg = (uint32_t)g * (uint32_t)s_wb_g / 100U;
    bb = (uint32_t)b * (uint32_t)s_wb_b / 100U;
    sum = rr + gg + bb;
    if (sum < COLOR_SUM_MIN) {
        return '-';                          /* 太暗/无球 */
    }
    rp = rr * 100U / sum;
    gp = gg * 100U / sum;
    bp = bb * 100U / sum;

    /* 蓝球必须明显偏蓝：白平衡后约 R26/G31/B43，空气约 33/33/33 */
    if ((bp >= COLOR_BLU_B_MIN) &&
        (bp >= rp + COLOR_BLU_MARGIN) && (bp >= gp + COLOR_BLU_MARGIN)) {
        return 'B';
    }
    /* 黄球：R/G 高、B 低（白平衡后约 47/32/21），先于红球判断，避免黄球落入红球条件 */
    if ((rp >= COLOR_YEL_R_MIN) && (gp >= COLOR_YEL_G_MIN) && (bp <= COLOR_YEL_B_MAX)) {
        return 'Y';
    }
    /* 红球：R 占比最高且明显高于 G/B（白平衡后约 43/27/30；旧 R/G>2.2 太严会漏判） */
    if ((rp >= COLOR_RED_R_MIN) &&
        (rp >= gp + COLOR_RED_RG_DIFF) &&
        (rp >= bp + COLOR_RED_RB_DIFF)) {
        return 'R';
    }
    return '-';
}
