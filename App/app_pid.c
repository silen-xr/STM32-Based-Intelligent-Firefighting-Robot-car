/**
 * app_pid.c - 增量式 PI + 位置式 PID
 */
#include "app_pid.h"

/* ================= 增量式 PI =================
 * delta = kp*(e - e_last) + ki*e
 * out  += delta，然后积分限幅(i_max) + 输出限幅(out_max)
 * 增量式的"积分"就是 out 的累加，两道限幅即抗积分饱和
 */
void PI_IncInit(PI_Inc_t *p, float kp, float ki, int32_t i_max, int32_t out_max)
{
    p->kp = kp;
    p->ki = ki;
    p->i_max = i_max;
    p->out_max = out_max;
    PI_IncReset(p);
}

void PI_IncReset(PI_Inc_t *p)
{
    p->out = 0;
    p->err = 0;
    p->err_last = 0;
}

void PI_IncSetParam(PI_Inc_t *p, float kp, float ki)
{
    p->kp = kp;
    p->ki = ki;
}

int32_t PI_IncUpdate(PI_Inc_t *p, int32_t target, int32_t feedback)
{
    int32_t err = target - feedback;
    float delta = p->kp * (float)(err - p->err_last) + p->ki * (float)err;

    p->out += (int32_t)delta;

    /* 积分限幅 */
    if (p->out > p->i_max)  { p->out = p->i_max; }
    if (p->out < -p->i_max) { p->out = -p->i_max; }
    /* 输出限幅 */
    if (p->out > p->out_max)  { p->out = p->out_max; }
    if (p->out < -p->out_max) { p->out = -p->out_max; }

    p->err = err;
    p->err_last = err;
    return p->out;
}

/* ================= 位置式 PID ================= */
void PID_PosInit(PID_Pos_t *p, float kp, float ki, float kd,
                 float i_max, float out_max)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->i_max = i_max;
    p->out_max = out_max;
    PID_PosReset(p);
}

void PID_PosReset(PID_Pos_t *p)
{
    p->integral = 0.0f;
    p->err = 0.0f;
    p->err_last = 0.0f;
}

float PID_PosUpdate(PID_Pos_t *p, float err)
{
    float d;
    float out;

    p->integral += err;
    if (p->integral > p->i_max)  { p->integral = p->i_max; }
    if (p->integral < -p->i_max) { p->integral = -p->i_max; }

    d = err - p->err_last;
    out = p->kp * err + p->ki * p->integral + p->kd * d;

    if (out > p->out_max)  { out = p->out_max; }
    if (out < -p->out_max) { out = -p->out_max; }

    p->err = err;
    p->err_last = err;
    return out;
}
