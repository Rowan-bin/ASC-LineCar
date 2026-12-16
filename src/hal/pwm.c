/*
 * pwm.c —— 两路软件 PWM
 *
 * 在 timer0_isr 里每 100us 调一次 pwm_tick()：
 *   s_cnt 从 0 数到 PWM_PERIOD_TICKS-1 然后回绕
 *   s_cnt < s_duty[ch] 时输出高，否则输出低
 *
 * ⚠️ s_duty / s_cnt 必须 volatile：主循环写、中断读，
 *    不加 volatile 会被 C51 优化成寄存器副本，中断永远读到旧值。
 */
#include "pwm.h"
#include "pinout.h"
#include "config.h"

static volatile unsigned char s_duty[2];
static volatile unsigned char s_cnt;

void pwm_init(void)
{
    s_duty[0] = 0;
    s_duty[1] = 0;
    s_cnt = 0;

    PIN_PWM_A = 0;
    PIN_PWM_B = 0;
}

void pwm_set_duty(unsigned char ch, unsigned char duty)
{
    if (ch > PWM_CH_B) {
        return;
    }
    if (duty > 100) {
        duty = 100;
    }
    s_duty[ch] = duty;
}

void pwm_tick(void)
{
    s_cnt++;
    if (s_cnt >= PWM_PERIOD_TICKS) {
        s_cnt = 0;
    }

    PIN_PWM_A = (s_cnt < s_duty[0]) ? 1 : 0;
    PIN_PWM_B = (s_cnt < s_duty[1]) ? 1 : 0;
}
