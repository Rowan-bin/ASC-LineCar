/*
 * motor_mix.c —— 差速混合、软启动、换向过零
 */
#include "motor_mix.h"

static int clamp_int(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 朝目标走一步；当前值与目标异号时，本步最多走到 0（换向过零） */
static int approach(int cur, int target, int step)
{
    int delta;
    int next;

    delta = target - cur;
    if (delta >  step) delta =  step;
    if (delta < -step) delta = -step;

    next = cur + delta;
    if (cur > 0 && target < 0 && next < 0) next = 0;
    if (cur < 0 && target > 0 && next > 0) next = 0;
    return next;
}

void motor_mix(int base, int diff, int pwm_max, motor_cmd_t *out)
{
    int l;
    int r;

    l = base + diff / 2;   /* 需要右转 -> 左轮加速 */
    r = base - diff / 2;

    out->left  = clamp_int(l, -pwm_max, pwm_max);
    out->right = clamp_int(r, -pwm_max, pwm_max);
}

void motor_slew_init(motor_slew_t *s, int ramp)
{
    s->cur_left = 0;
    s->cur_right = 0;
    s->ramp = ramp;
    if (s->ramp < 1) {
        s->ramp = 1;
    }
}

void motor_slew_step(motor_slew_t *s, const motor_cmd_t *target, motor_cmd_t *out)
{
    s->cur_left  = approach(s->cur_left,  target->left,  s->ramp);
    s->cur_right = approach(s->cur_right, target->right, s->ramp);

    out->left  = s->cur_left;
    out->right = s->cur_right;
}
