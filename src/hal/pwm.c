/*
 * pwm.c —— 两路软件 PWM（寄存器层）
 *
 * 纯逻辑（百分数 -> tick 换算）在 pwm_calc.c，PC 可测。
 * 这个文件只做两件事：保存换算结果、在中断里比较并翻转引脚。
 */
#include "pwm.h"
#include "pwm_calc.h"
#include "pinout.h"
#include "config.h"

/*
 * 已换算成 tick 数的占空比。
 * ⚠️ 必须 volatile：主循环写、中断读，不加会被 C51 优化成寄存器副本。
 * ⚠️ 类型是 unsigned char，PWM_PERIOD_TICKS 不能超过 255。
 */
static volatile unsigned char s_duty_ticks[2];
static volatile unsigned char s_cnt;

void pwm_init(void)
{
    s_duty_ticks[0] = 0;
    s_duty_ticks[1] = 0;
    s_cnt = 0;

    PIN_PWM_A = 0;
    PIN_PWM_B = 0;
}

void pwm_set_duty(unsigned char ch, unsigned char percent)
{
    if (ch > PWM_CH_B) {
        return;
    }

    /*
     * 换算交给 pwm_calc.c（纯函数，有单元测试覆盖边界）。
     * ⚠️ 不能在 ISR 里按百分数直接比较 —— 那样 PWM_PERIOD_TICKS != 100 时
     *    50% 会变成 100%（2026-12-17 Codex 复核发现的 bug）。
     */
    s_duty_ticks[ch] = pwm_percent_to_ticks(percent, PWM_PERIOD_TICKS);
}

void pwm_tick(void)
{
    s_cnt++;
    if (s_cnt >= PWM_PERIOD_TICKS) {
        s_cnt = 0;
    }

    PIN_PWM_A = (s_cnt < s_duty_ticks[0]) ? 1 : 0;
    PIN_PWM_B = (s_cnt < s_duty_ticks[1]) ? 1 : 0;
}
