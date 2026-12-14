/*
 * pid.c —— 位置式 PID，带条件积分抗饱和
 */
#include "pid.h"

void pid_init(pid_t *p, float kp, float ki, float kd,
              float out_min, float out_max, float integral_max)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->out_min = out_min;
    p->out_max = out_max;
    p->integral_max = integral_max;

    p->integral = 0.0;
    p->prev_error = 0.0;
    p->primed = 0;
}

void pid_reset(pid_t *p)
{
    p->integral = 0.0;
    p->prev_error = 0.0;
    p->primed = 0;
}

float pid_step(pid_t *p, float error, float dt)
{
    float p_term;
    float d_term;
    float deriv;
    float raw;
    float out;

    p_term = p->kp * error;

    /*
     * 微分项：第一次调用没有"上一拍误差"，此时微分取 0。
     * 否则第一拍会出现 (error - 0)/dt 的巨大冲击，发车瞬间猛打方向。
     */
    if (p->primed) {
        deriv = (error - p->prev_error) / dt;
    } else {
        deriv = 0.0;
        p->primed = 1;
    }
    d_term = p->kd * deriv;
    p->prev_error = error;

    /*
     * 条件积分抗饱和：
     * 先看"不积分的话输出会到哪"（raw）。如果 raw 已经顶到上限、而误差还同号，
     * 说明再积分只会让饱和更严重 -> 这一次不积分。
     */
    raw = p_term + p->integral + d_term;
    if (p->ki != 0.0) {
        if (!((raw > p->out_max && error > 0.0) ||
              (raw < p->out_min && error < 0.0))) {
            p->integral += p->ki * error * dt;
            if (p->integral >  p->integral_max) p->integral =  p->integral_max;
            if (p->integral < -p->integral_max) p->integral = -p->integral_max;
        }
    }

    out = p_term + p->integral + d_term;
    if (out > p->out_max) out = p->out_max;
    if (out < p->out_min) out = p->out_min;
    return out;
}
