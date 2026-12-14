/*
 * odometer.c —— 里程估算（无编码器时按占空比线性估速）
 */
#include "odometer.h"

void odometer_reset(odometer_t *o)
{
    o->dist_mm = 0.0f;
    o->speed_mm_s = 0.0f;
}

void odometer_step(odometer_t *o, int pwm_percent, float mm_s_at_full, float dt)
{
    int p;

    p = (pwm_percent < 0) ? -pwm_percent : pwm_percent;
    if (p > 100) {
        p = 100;
    }

    o->speed_mm_s = mm_s_at_full * (float)p / 100.0f;
    o->dist_mm += o->speed_mm_s * dt;
}
