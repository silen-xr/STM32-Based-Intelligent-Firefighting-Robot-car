/**
 * app_chassis.h - 差速底盘 + 20ms 速度环（增量式 PI x2）
 */
#ifndef APP_CHASSIS_H
#define APP_CHASSIS_H

#include <stdint.h>

void    Chassis_Init(void);
void    Chassis_SetTargetCounts(int16_t left, int16_t right);  /* 目标: counts/20ms */
void    Chassis_SetVelocityLR(float v_left_mmps, float v_right_mmps);
void    Chassis_SetVelocity(float v_mmps, float w_degps);      /* w>0 = 右转 */
void    Chassis_Stop(void);          /* 目标清零 + PI 复位 + 刹车（保持） */
void    Chassis_Update20ms(void);    /* 读编码器 -> PI -> 写 PWM，唯一入口 */
int16_t Chassis_GetSpeedL(void);     /* 实测速度 counts/20ms */
int16_t Chassis_GetSpeedR(void);
int16_t Chassis_GetTargetL(void);
int16_t Chassis_GetTargetR(void);
void    Chassis_ResetOdom(void);
void    Chassis_GetOdom(int32_t *left, int32_t *right);   /* 累计编码器计数 */

#endif /* APP_CHASSIS_H */
