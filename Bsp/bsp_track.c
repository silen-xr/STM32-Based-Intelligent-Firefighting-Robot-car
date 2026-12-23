/**
 * bsp_track.c - 5 路循迹读取与加权偏差
 * 偏差权重: TRACK1..5 = -2,-1,0,+1,+2（正=线在车体右侧）
 * 极性由 app_config.h 的 TRACK_BLACK_LEVEL / TRACK_DIR_REVERSE 决定
 */
#include "bsp_track.h"
#include "app_config.h"

static GPIO_TypeDef *const s_port[5] = {GPIOB, GPIOB, GPIOB, GPIOB, GPIOB};
static const uint16_t      s_pin[5]  = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_3,
                                        GPIO_PIN_4, GPIO_PIN_5};
static float s_last_err = 0.0f;
static uint8_t s_lost = 1;

void Track_Init(void)
{
    s_last_err = 0.0f;
    s_lost = 1;
}

uint8_t Track_GetMask(void)
{
    uint8_t m = 0;
    uint8_t i;
    for (i = 0; i < 5; i++) {
        uint8_t lv = (HAL_GPIO_ReadPin(s_port[i], s_pin[i]) == GPIO_PIN_SET) ? 1U : 0U;
        uint8_t on;
#if TRACK_BLACK_LEVEL
        on = lv;                 /* 高电平 = 黑线 */
#else
        on = (uint8_t)!lv;       /* 低电平 = 黑线 */
#endif
        if (on) {
#if TRACK_DIR_REVERSE
            m |= (uint8_t)(1U << (4U - i));
#else
            m |= (uint8_t)(1U << i);
#endif
        }
    }
    return m;
}

float Track_GetError(void)
{
    static const float w[5] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};
    uint8_t m = Track_GetMask();
    float sum = 0.0f;
    int cnt = 0;
    uint8_t i;

    for (i = 0; i < 5; i++) {
        if ((m >> i) & 1U) {
            sum += w[i];
            cnt++;
        }
    }
    if (cnt == 0) {
        s_lost = 1;
        return s_last_err;       /* 脱线：保持上次偏差，供恢复用 */
    }
    s_lost = 0;
    s_last_err = sum / (float)cnt;
    return s_last_err;
}

uint8_t Track_IsLineLost(void)
{
    return s_lost;
}
