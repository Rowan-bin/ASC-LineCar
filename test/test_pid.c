/*
 * test_pid.c —— PID 自测
 * 重点验三件事：方向对不对、限幅、积分抗饱和（最容易写错的地方）。
 */
#include <stdio.h>
#include "pid.h"

static int g_pass = 0;
static int g_fail = 0;

#define DT (0.01f)   /* 10ms 控制周期 */

static float fabs_f(float v)
{
    return (v < 0.0f) ? -v : v;
}

static void check(int cond, const char *name, float got, float want)
{
    if (cond) {
        g_pass++;
        printf("  PASS  %-40s (got %.4f)\n", name, got);
    } else {
        g_fail++;
        printf("  FAIL  %-40s got %.4f, want %.4f\n", name, got, want);
    }
}

static void check_near(float got, float want, float tol, const char *name)
{
    check(fabs_f(got - want) <= tol, name, got, want);
}

static void test_init_reset(void)
{
    pid_t p;

    printf("[init/reset]\n");
    pid_init(&p, 1.0f, 2.0f, 3.0f, -10.0f, 10.0f, 5.0f);
    check(p.integral == 0.0f, "init 后积分为 0", p.integral, 0.0f);
    check(p.primed == 0, "init 后未喂过数据", p.primed, 0);

    pid_step(&p, 1.0f, DT);
    pid_reset(&p);
    check(p.integral == 0.0f, "reset 后积分为 0", p.integral, 0.0f);
    check(p.prev_error == 0.0f, "reset 后上一拍误差为 0", p.prev_error, 0.0f);
    check(p.primed == 0, "reset 后 primed 归零", p.primed, 0);
}

static void test_direction_and_p(void)
{
    pid_t p;
    float out;

    printf("[方向 + 比例项]\n");

    /* 只有比例：error>0（需右转）-> 输出必须 >0 */
    pid_init(&p, 10.0f, 0.0f, 0.0f, -100.0f, 100.0f, 0.0f);
    out = pid_step(&p, 0.5f, DT);
    check_near(out, 5.0f, 0.0001f, "error=+0.5 kp=10 -> +5（需右转）");

    out = pid_step(&p, -0.5f, DT);
    check_near(out, -5.0f, 0.0001f, "error=-0.5 kp=10 -> -5（需左转）");
}

static void test_first_step_no_derivative_kick(void)
{
    pid_t p;
    float out;

    printf("[首拍无微分冲击]\n");

    /*
     * kd=0.5、限幅放到 ±1000，保证下面每一拍都【不会饱和】
     * （第一版用 kd=1000、限幅 ±100，第三拍微分项算出 50000 被限到 100，
     *   期望没考虑限幅 -> 假失败。教训：写期望前先确认输出不会碰到限幅。）
     */
    pid_init(&p, 1.0f, 0.0f, 0.5f, -1000.0f, 1000.0f, 0.0f);

    /* 首拍：若把 (error-0)/dt 当微分，会是 0.5*100=50；正确应为只有比例项 1.0 */
    out = pid_step(&p, 1.0f, DT);
    check_near(out, 1.0f, 0.0001f, "首拍只有比例项，没有微分冲击");

    /* 误差不变 -> 微分项为 0 */
    out = pid_step(&p, 1.0f, DT);
    check_near(out, 1.0f, 0.0001f, "误差不变时微分项为 0");

    /* 误差 +0.5 -> d = 0.5/0.01 = 50，d_term = 0.5*50 = 25；out = 1.5 + 25 = 26.5 */
    out = pid_step(&p, 1.5f, DT);
    check_near(out, 26.5f, 0.0001f, "误差 +0.5 时微分项正确");
}

static void test_clamp(void)
{
    pid_t p;
    float out;

    printf("[输出限幅]\n");
    pid_init(&p, 100.0f, 0.0f, 0.0f, -60.0f, 60.0f, 0.0f);
    out = pid_step(&p, 1.0f, DT);
    check_near(out, 60.0f, 0.0001f, "error=+1 -> 顶到上限 60");

    out = pid_step(&p, -1.0f, DT);
    check_near(out, -60.0f, 0.0001f, "error=-1 -> 顶到下限 -60");
}

static void test_conditional_integral(void)
{
    pid_t p;
    float out;
    int i;

    printf("[条件积分抗饱和]\n");

    /* kp=20, out_max=10：error=1 时 p_term=20 已饱和且误差同号 -> 不该积分 */
    pid_init(&p, 20.0f, 1.0f, 0.0f, -10.0f, 10.0f, 100.0f);
    for (i = 0; i < 50; i++) {
        out = pid_step(&p, 1.0f, DT);
    }
    check_near(p.integral, 0.0f, 0.0001f, "饱和且同号时积分保持 0");
    check_near(out, 10.0f, 0.0001f, "输出稳定在上限");

    /* 不饱和时正常积分：kp=1, error=0.5 -> p=0.5，积分应增长 */
    pid_init(&p, 1.0f, 2.0f, 0.0f, -100.0f, 100.0f, 100.0f);
    for (i = 0; i < 10; i++) {
        out = pid_step(&p, 0.5f, DT);
    }
    check_near(p.integral, 2.0f * 0.5f * DT * 10.0f, 0.0001f, "未饱和时积分正常累积");
}

static void test_integral_limit(void)
{
    pid_t p;
    int i;

    printf("[积分限幅]\n");
    pid_init(&p, 1.0f, 100.0f, 0.0f, -1000.0f, 1000.0f, 3.0f);
    for (i = 0; i < 200; i++) {
        pid_step(&p, 0.5f, DT);
    }
    check_near(p.integral, 3.0f, 0.0001f, "积分顶到 integral_max 后不再增长");

    pid_reset(&p);
    for (i = 0; i < 200; i++) {
        pid_step(&p, -0.5f, DT);
    }
    check_near(p.integral, -3.0f, 0.0001f, "反向积分顶到 -integral_max");
}

int main(void)
{
    printf("==== pid 自测 ====\n");
    test_init_reset();
    test_direction_and_p();
    test_first_step_no_derivative_kick();
    test_clamp();
    test_conditional_integral();
    test_integral_limit();
    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
