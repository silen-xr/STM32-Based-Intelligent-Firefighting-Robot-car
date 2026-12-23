/**
 * app_pid.h - 两种控制器：
 *   PI_Inc_t  : 增量式 PI（速度环用），输出 = 历史输出累加，天然抗积分饱和
 *   PID_Pos_t : 位置式 PID（循迹环用），带积分限幅 + 输出限幅
 */
#ifndef APP_PID_H
#define APP_PID_H

#include <stdint.h>

/* ---------- 增量式 PI（速度环） ---------- */
typedef struct {
    float   kp, ki;
    int32_t out;        /* 当前输出 = 上一拍输出 + 增量，已限幅 */
    int32_t out_max;    /* 输出限幅（±3599） */
    int32_t i_max;      /* 积分（输出累加）限幅 */
    int32_t err;
    int32_t err_last;
} PI_Inc_t;

void    PI_IncInit(PI_Inc_t *p, float kp, float ki, int32_t i_max, int32_t out_max);
void    PI_IncReset(PI_Inc_t *p);                        /* 停车/换状态时清零 */
void    PI_IncSetParam(PI_Inc_t *p, float kp, float ki); /* 串口在线调参 */
int32_t PI_IncUpdate(PI_Inc_t *p, int32_t target, int32_t feedback);

/* ---------- 位置式 PID（循迹环） ---------- */
typedef struct {
    float kp, ki, kd;
    float integral, i_max;
    float out_max;
    float err, err_last;
} PID_Pos_t;

void  PID_PosInit(PID_Pos_t *p, float kp, float ki, float kd,
                  float i_max, float out_max);
void  PID_PosReset(PID_Pos_t *p);
float PID_PosUpdate(PID_Pos_t *p, float err);   /* 直接传入误差，返回输出 */

#endif /* APP_PID_H */
