/*
 * test_key_calc.c —— 按键边沿检测自测
 *
 * 【为什么这个测试重要】
 * 2026-12-17 实验板实测：上电瞬间电机自己转起来，违反"上电静止"（罚 20s）。
 * 当时的判定只有"单样本实测"（烧录后看电机响不响），没有自动化覆盖。
 * 抽成纯函数后，"上电时按键恰好处在按下状态"这种场景就能钉死。
 */
#include <stdio.h>
#include "key_calc.h"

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

int main(void)
{
    key_state_t ks;

    printf("==== key_calc 自测 ====\n");

    printf("[极性 0（按下接地）：上电时松开]\n");
    key_state_init(&ks, 1, 0);                 /* raw=1 高电平 -> 松开 */
    check(ks.armed == 1, "上电松开 -> 已武装", ks.armed, 1);
    check(key_state_step(&ks, 0, 0) == 1, "按下 -> 触发", 1, 1);
    check(key_state_step(&ks, 0, 0) == 0, "按住不放 -> 不重复触发", 0, 0);
    check(key_state_step(&ks, 1, 0) == 0, "松开 -> 不触发", 0, 0);
    check(key_state_step(&ks, 0, 0) == 1, "再按 -> 再次触发", 1, 1);

    printf("[极性 0：上电时就是按下状态（防误发车）]\n");
    key_state_init(&ks, 0, 0);                 /* raw=0 低电平 -> 按下 */
    check(ks.armed == 0, "上电按下 -> 未武装", ks.armed, 0);
    check(key_state_step(&ks, 0, 0) == 0, "持续按住 -> 不触发", 0, 0);
    check(key_state_step(&ks, 0, 0) == 0, "再过一拍仍不触发", 0, 0);
    check(key_state_step(&ks, 1, 0) == 0, "松开 -> 不触发", 0, 0);
    check(key_state_step(&ks, 0, 0) == 1, "松开后再按 -> 触发", 1, 1);

    printf("[极性 1（按下输出高）]\n");
    key_state_init(&ks, 0, 1);                 /* raw=0 -> 松开 */
    check(ks.armed == 1, "上电松开 -> 已武装", ks.armed, 1);
    check(key_state_step(&ks, 1, 1) == 1, "按下 -> 触发", 1, 1);
    check(key_state_step(&ks, 1, 1) == 0, "按住不放 -> 不重复", 0, 0);

    key_state_init(&ks, 1, 1);                 /* raw=1 -> 按下 */
    check(ks.armed == 0, "上电按下 -> 未武装", ks.armed, 0);
    check(key_state_step(&ks, 1, 1) == 0, "持续按住 -> 不触发", 0, 0);
    check(key_state_step(&ks, 0, 1) == 0, "松开 -> 不触发", 0, 0);
    check(key_state_step(&ks, 1, 1) == 1, "松开后再按 -> 触发", 1, 1);

    printf("[引脚悬空漂移：0/1 反复跳]\n");
    key_state_init(&ks, 1, 0);
    check(key_state_step(&ks, 0, 0) == 1, "第一次掉到低 -> 触发", 1, 1);
    check(key_state_step(&ks, 1, 0) == 0, "弹回高 -> 不触发", 0, 0);
    check(key_state_step(&ks, 0, 0) == 1, "再次掉到低 -> 又触发", 1, 1);

    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
