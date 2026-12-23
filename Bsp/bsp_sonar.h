/**
 * bsp_sonar.h - HC-SR04 超声波测距（TRIG=PB10, ECHO=PB11）
 * 阻塞测量，最长约 30ms，只能放在 100ms 档调用，严禁进 20ms 控制环
 */
#ifndef BSP_SONAR_H
#define BSP_SONAR_H

#include "stm32f1xx_hal.h"

void  Sonar_Init(void);
float Sonar_GetDistanceCM(void);   /* 返回 0 表示超时/超量程 */

#endif /* BSP_SONAR_H */
