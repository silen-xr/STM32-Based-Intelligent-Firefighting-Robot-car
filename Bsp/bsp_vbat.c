/**
 * bsp_vbat.c - 电池电压采样
 * 实际电压 = raw × 3.3 / 4096 × 分压比(4.0303)
 * ADC 上电必须校准一次，否则有几十 mV 偏差
 */
#include "bsp_vbat.h"
#include "adc.h"
#include "app_config.h"

void Vbat_Init(void)
{
    HAL_ADCEx_Calibration_Start(&hadc1);
}

uint16_t Vbat_GetRaw(void)
{
    uint16_t raw = 0;
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
        raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);
    return raw;
}

float Vbat_GetVoltage(void)
{
    return (float)Vbat_GetRaw() * 3.3f / 4096.0f * VBAT_DIV_RATIO;
}
