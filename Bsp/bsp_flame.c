/**
 * bsp_flame.c - 5 路火焰传感器读取与方向判定
 * 极性由 app_config.h 的 FLAME_ACTIVE_LOW 决定（实测后一行改）
 * 中路(bit2)为备用位，未接传感器时永远为 0，方向算法不受影响
 */
#include "bsp_flame.h"
#include "app_config.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} FlamePin_t;

/* bit0~4 = L1, L2, M(备用), R1, R2 */
static const FlamePin_t s_tab[5] = {
    {GPIOA, GPIO_PIN_2},     /* L1 */
    {GPIOA, GPIO_PIN_3},     /* L2 */
    {0,     0},              /* M  备用位，未接 */
    {GPIOC, GPIO_PIN_14},    /* R1 */
    {GPIOC, GPIO_PIN_15},    /* R2 */
};

void Flame_Init(void)
{
    /* CubeMX 已配 GPIO_Input，无额外动作 */
}

uint8_t Flame_GetMask(void)
{
    uint8_t m = 0;
    uint8_t i;
    for (i = 0; i < 5; i++) {
        uint8_t on;
        if (s_tab[i].port == 0) {
            continue;                    /* 备用位未接 */
        }
#if FLAME_ACTIVE_LOW
        on = (HAL_GPIO_ReadPin(s_tab[i].port, s_tab[i].pin) == GPIO_PIN_RESET) ? 1U : 0U;
#else
        on = (HAL_GPIO_ReadPin(s_tab[i].port, s_tab[i].pin) == GPIO_PIN_SET) ? 1U : 0U;
#endif
        if (on) {
            m |= (uint8_t)(1U << i);
        }
    }
    return m;
}

int8_t Flame_GetDirection(void)
{
    static const int8_t w[5] = {-2, -1, 0, 1, 2};
    uint8_t m = Flame_GetMask();
    int16_t sum = 0;
    int cnt = 0;
    uint8_t i;

    if (m == 0) {
        return 99;
    }
    for (i = 0; i < 5; i++) {
        if ((m >> i) & 1U) {
            sum += w[i];
            cnt++;
        }
    }
    return (int8_t)(sum / cnt);
}
