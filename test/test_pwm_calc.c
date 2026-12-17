/*
 * test_pwm_calc.c —— PWM 占空比换算自测
 *
 * 【为什么这个测试重要】
 * 2026-12-17 Codex 复核发现：旧代码在中断里直接拿百分数和相位计数比较，
 * PWM_PERIOD_TICKS 从 100 改成 50 时，50% 占空比会变成 100%。
 * 这个 bug 之所以能存在，是因为换算逻辑被 reg52.h 绑死在 hal/pwm.c 里，
 * PC 测不了。抽成纯函数后就能用边界用例钉死。
 */
#include <stdio.h>
#include "pwm_calc.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *name, long got, long want)
{
    if (cond) {
        g_pass++;
        printf("  PASS  %-38s (got %ld)\n", name, got);
    } else {
        g_fail++;
        printf("  FAIL  %-38s got %ld, want %ld\n", name, got, want);
    }
}

int main(void)
{
    printf("==== pwm_calc 自测 ====\n");

    printf("[period=100：必须与旧行为一致]\n");
    check(pwm_percent_to_ticks(0, 100) == 0, "0%", 0, 0);
    check(pwm_percent_to_ticks(1, 100) == 1, "1%", 1, 1);
    check(pwm_percent_to_ticks(50, 100) == 50, "50%", 50, 50);
    check(pwm_percent_to_ticks(100, 100) == 100, "100%", 100, 100);

    printf("[period=50：旧代码在这里会全部退化成 100%%]\n");
    check(pwm_percent_to_ticks(0, 50) == 0, "0% of 50", 0, 0);
    check(pwm_percent_to_ticks(50, 50) == 25, "50% of 50 = 25", 25, 25);
    check(pwm_percent_to_ticks(100, 50) == 50, "100% of 50 = 50", 50, 50);
    check(pwm_percent_to_ticks(20, 50) == 10, "20% of 50 = 10", 10, 10);

    printf("[四舍五入]\n");
    check(pwm_percent_to_ticks(33, 50) == 17, "33% of 50 = 16.5 -> 17", 17, 17);
    check(pwm_percent_to_ticks(1, 50) == 1, "1% of 50 = 0.5 -> 1", 1, 1);
    check(pwm_percent_to_ticks(66, 50) == 33, "66% of 50 = 33", 33, 33);

    printf("[边界与异常输入]\n");
    check(pwm_percent_to_ticks(101, 100) == 100, "101 截断到 100", 100, 100);
    check(pwm_percent_to_ticks(255, 100) == 100, "255 截断到 100", 100, 100);
    check(pwm_percent_to_ticks(100, 255) == 255, "period=255 满值", 255, 255);
    check(pwm_percent_to_ticks(50, 1) == 1, "period=1 时 50% -> 1", 1, 1);
    check(pwm_percent_to_ticks(0, 1) == 0, "period=1 时 0% -> 0", 0, 0);
    check(pwm_percent_to_ticks(100, 0) == 0, "period=0 不越界", 0, 0);

    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
