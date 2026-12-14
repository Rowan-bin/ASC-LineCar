/*
 * test_odometer.c —— 里程估算自测
 */
#include <stdio.h>
#include "odometer.h"

static int g_pass = 0;
static int g_fail = 0;

static float fabs_f(float v)
{
    return (v < 0.0f) ? -v : v;
}

static void check_near(float got, float want, float tol, const char *name)
{
    if (fabs_f(got - want) <= tol) {
        g_pass++;
        printf("  PASS  %-40s (got %.2f)\n", name, got);
    } else {
        g_fail++;
        printf("  FAIL  %-40s got %.2f, want %.2f\n", name, got, want);
    }
}

int main(void)
{
    odometer_t o;
    int i;

    printf("==== odometer 自测 ====\n");

    odometer_reset(&o);
    check_near(o.dist_mm, 0.0f, 0.001f, "reset 后里程为 0");
    check_near(o.speed_mm_s, 0.0f, 0.001f, "reset 后速度为 0");

    /* 占空比 100% -> 速度 = 满速 */
    odometer_reset(&o);
    odometer_step(&o, 100, 900.0f, 0.01f);
    check_near(o.speed_mm_s, 900.0f, 0.001f, "pwm=100 -> 900 mm/s");
    check_near(o.dist_mm, 9.0f, 0.001f, "一拍 10ms 走 9mm");

    /* 占空比 50% -> 速度一半 */
    odometer_reset(&o);
    odometer_step(&o, 50, 900.0f, 0.01f);
    check_near(o.speed_mm_s, 450.0f, 0.001f, "pwm=50 -> 450 mm/s");

    /* 负占空比取绝对值 */
    odometer_reset(&o);
    odometer_step(&o, -50, 900.0f, 0.01f);
    check_near(o.speed_mm_s, 450.0f, 0.001f, "pwm=-50 按 50 算");

    /* 超 100 钳到 100 */
    odometer_reset(&o);
    odometer_step(&o, 150, 900.0f, 0.01f);
    check_near(o.speed_mm_s, 900.0f, 0.001f, "pwm=150 钳到 100");

    /* 累计 100 拍 */
    odometer_reset(&o);
    for (i = 0; i < 100; i++) {
        odometer_step(&o, 70, 900.0f, 0.01f);
    }
    check_near(o.dist_mm, 630.0f, 0.01f, "pwm=70 跑 1 秒累计 630mm");

    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
