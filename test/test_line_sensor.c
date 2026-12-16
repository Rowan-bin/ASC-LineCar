/*
 * test_line_sensor.c —— 探头判定与偏差的自测
 *
 * 跑法：test\run_tests.ps1
 * 纯 PC 测试，不需要硬件。
 */
#include <stdio.h>
#include "line_sensor.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *name, long got, long want)
{
    if (cond) {
        g_pass++;
        printf("  PASS  %-34s (got %ld)\n", name, got);
    } else {
        g_fail++;
        printf("  FAIL  %-34s got %ld, want %ld\n", name, got, want);
    }
}

static void test_classify(void)
{
    printf("[classify] 8 种组合\n");
    check(line_classify(0x00) == LINE_LOST,       "000 -> LOST",       line_classify(0x00), LINE_LOST);
    check(line_classify(0x02) == LINE_CENTER,     "010 -> CENTER",     line_classify(0x02), LINE_CENTER);
    check(line_classify(0x03) == LINE_LEFT,       "110 -> LEFT",       line_classify(0x03), LINE_LEFT);
    check(line_classify(0x06) == LINE_RIGHT,      "011 -> RIGHT",      line_classify(0x06), LINE_RIGHT);
    check(line_classify(0x01) == LINE_HARD_LEFT,  "100 -> HARD_LEFT",  line_classify(0x01), LINE_HARD_LEFT);
    check(line_classify(0x04) == LINE_HARD_RIGHT, "001 -> HARD_RIGHT", line_classify(0x04), LINE_HARD_RIGHT);
    check(line_classify(0x07) == LINE_CROSS,      "111 -> CROSS",      line_classify(0x07), LINE_CROSS);
    /*
     * 101（左右压线、中间没压）按丢线处理，不算十字。
     * 2026-12-16 Codex 异常注入实测：101 当十字时，直道误读一次 10ms 毛刺
     * 就会多计一次十字 -> 车提前 3.8 秒停在错误路段。
     */
    check(line_classify(0x05) == LINE_LOST,       "101 -> LOST（不算十字）", line_classify(0x05), LINE_LOST);
}

static void test_error(void)
{
    printf("[error] 加权偏差（负=左转 正=右转）\n");
    check(line_error_q(0x02) ==     0, "010 -> 0",     line_error_q(0x02), 0);
    check(line_error_q(0x03) ==  -500, "110 -> -500",  line_error_q(0x03), -500);
    check(line_error_q(0x06) ==   500, "011 -> +500",  line_error_q(0x06), 500);
    check(line_error_q(0x01) == -1000, "100 -> -1000", line_error_q(0x01), -1000);
    check(line_error_q(0x04) ==  1000, "001 -> +1000", line_error_q(0x04), 1000);
    check(line_error_q(0x00) ==     0, "000 -> 0（调用方须先 classify）", line_error_q(0x00), 0);
    check(line_error_q(0x07) ==     0, "111 -> 0（调用方须先 classify）", line_error_q(0x07), 0);

    /* 符号方向必须是"需要的转向"：左探头压线 -> 车偏右 -> 需要左转 -> 负 */
    check(line_error_q(SENSOR_LEFT) < 0, "左压线 -> 需左转 -> 负", line_error_q(SENSOR_LEFT), -1000);
    check(line_error_q(SENSOR_RIGHT) > 0, "右压线 -> 需右转 -> 正", line_error_q(SENSOR_RIGHT), 1000);
}

static void test_raw(void)
{
    unsigned char raw;

    printf("[raw] 原始电平 -> 掩码\n");

    /*
     * 低电平压线（active_level=0）：raw 的 bit=0 才算压线。
     * raw = 0b101 -> 左=高(不压) 中=低(压) 右=高(不压) -> 掩码应为 0b010 = 0x02
     * （第一版期望写成 0x03 是错的：把"raw 的 bit=1"误当成压线了）
     */
    raw = 0x05;   /* bit0=1 bit1=0 bit2=1 */
    check(sensor_mask_from_raw(raw, 0) == 0x02, "active=0 raw=101 -> 010", sensor_mask_from_raw(raw, 0), 0x02);

    /* 低电平压线：raw=0b010（左右都低）-> 掩码应为 0b101 = 0x05 */
    raw = 0x02;
    check(sensor_mask_from_raw(raw, 0) == 0x05, "active=0 raw=010 -> 101", sensor_mask_from_raw(raw, 0), 0x05);

    /* 高电平压线（active_level=1）：raw=0b010 -> 掩码 0x02 */
    raw = 0x02;
    check(sensor_mask_from_raw(raw, 1) == 0x02, "active=1 raw=010 -> 010", sensor_mask_from_raw(raw, 1), 0x02);

    /* 高位噪声应被屏蔽：raw=0xF5 -> 有效位仍是 0b101 -> 掩码 0x02 */
    raw = 0xF5;
    check(sensor_mask_from_raw(raw, 0) == 0x02, "高位噪声被屏蔽", sensor_mask_from_raw(raw, 0), 0x02);
}

int main(void)
{
    printf("==== line_sensor 自测 ====\n");
    test_classify();
    test_error();
    test_raw();
    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
