/**
 * bsp_encoder.c - MG513 霍尔编码器读取
 * 读 CNT 必须 (int16_t) 强转：反转时 CNT 向下计数，负值即方向
 */
#include "bsp_encoder.h"
#include "tim.h"
#include "app_config.h"

void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);   /* 左 */
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);   /* 右 */
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
}

int16_t Encoder_ReadDeltaL(void)
{
    int16_t v = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    return (int16_t)(v * ENC_L_SIGN);
}

int16_t Encoder_ReadDeltaR(void)
{
    int16_t v = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    return (int16_t)(v * ENC_R_SIGN);
}

float Encoder_CountsToMM(int16_t counts)
{
    return (float)counts / COUNTS_PER_MM;
}

float Encoder_CountsToMmps(int16_t counts)
{
    /* counts / 20ms -> counts * 50 / s -> mm/s */
    return (float)counts * 50.0f / COUNTS_PER_MM;
}
