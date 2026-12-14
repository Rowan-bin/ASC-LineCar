/*
 * test_motor_mix.c —— 差速混合 + 软启动 + 换向过零 自测
 */
#include <stdio.h>
#include "motor_mix.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *name, long got, long want)
{
    if (cond) {
        g_pass++;
        printf("  PASS  %-42s (got %ld)\n", name, got);
    } else {
        g_fail++;
        printf("  FAIL  %-42s got %ld, want %ld\n", name, got, want);
    }
}

static void test_mix_basic(void)
{
    motor_cmd_t c;

    printf("[差速混合：方向]\n");
    motor_mix(70, 0, 100, &c);
    check(c.left == 70 && c.right == 70, "diff=0 -> 左右相等", c.left, 70);

    motor_mix(70, 40, 100, &c);
    check(c.left > c.right, "diff>0（需右转）-> 左轮更快", c.left, 90);
    check(c.left == 90 && c.right == 50, "diff=+40 base=70 -> 90/50", c.right, 50);

    motor_mix(70, -40, 100, &c);
    check(c.left < c.right, "diff<0（需左转）-> 右轮更快", c.left, 50);
    check(c.left == 50 && c.right == 90, "diff=-40 base=70 -> 50/90", c.right, 90);
}

static void test_mix_clamp(void)
{
    motor_cmd_t c;

    printf("[差速混合：限幅]\n");
    motor_mix(90, 60, 100, &c);
    check(c.left == 100, "base=90 diff=+60 -> 左轮限到 100", c.left, 100);
    check(c.right == 60, "base=90 diff=+60 -> 右轮 60", c.right, 60);

    motor_mix(-20, -80, 100, &c);
    check(c.left >= -100 && c.right <= 100, "负值也不越界", c.left, -60);
}

static void test_slew_soft_start(void)
{
    motor_slew_t s;
    motor_cmd_t target;
    motor_cmd_t out;
    int i;

    printf("[软启动]\n");
    motor_slew_init(&s, 2);
    target.left = 70;
    target.right = 70;

    motor_slew_step(&s, &target, &out);
    check(out.left == 2, "第 1 拍只涨 2（不是直接 70）", out.left, 2);

    for (i = 0; i < 100; i++) {
        motor_slew_step(&s, &target, &out);
    }
    check(out.left == 70, "足够多拍后到达目标 70", out.left, 70);
}

static void test_slew_zero_cross(void)
{
    motor_slew_t s;
    motor_cmd_t target;
    motor_cmd_t out;
    int crossed_zero_early;

    printf("[换向过零]\n");

    /* 当前 +50，目标 -50，每拍最多变 10：必须先降到 0 再往负走 */
    motor_slew_init(&s, 10);
    s.cur_left = 50;
    s.cur_right = 50;
    target.left = -50;
    target.right = -50;

    crossed_zero_early = 0;
    for (;;) {
        motor_slew_step(&s, &target, &out);
        if (s.cur_left == -50) break;
        if (out.left < 0 && s.cur_left > 0) crossed_zero_early = 1;
        if (out.left > 0 && s.cur_left < 0) crossed_zero_early = 1;
    }
    check(crossed_zero_early == 0, "从 +50 到 -50 过程中没有跳过 0", out.left, -50);

    /* 步长很大时也不许一步越过 0 */
    motor_slew_init(&s, 100);
    s.cur_left = 50;
    s.cur_right = 50;
    target.left = -50;
    target.right = -50;
    motor_slew_step(&s, &target, &out);
    check(out.left == 0, "步长 100 时一步只走到 0，不越零", out.left, 0);

    motor_slew_step(&s, &target, &out);
    check(out.left == -50, "下一拍才到 -50", out.left, -50);
}

static void test_slew_ramp_guard(void)
{
    motor_slew_t s;

    printf("[ramp 下限保护]\n");
    motor_slew_init(&s, 0);
    check(s.ramp == 1, "ramp=0 被修正为 1（避免卡死）", s.ramp, 1);
}

int main(void)
{
    printf("==== motor_mix 自测 ====\n");
    test_mix_basic();
    test_mix_clamp();
    test_slew_soft_start();
    test_slew_zero_cross();
    test_slew_ramp_guard();
    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
