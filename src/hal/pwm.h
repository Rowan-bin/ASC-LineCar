/*
 * pwm.h —— 两路软件 PWM
 *
 * 【为什么是软件 PWM】STC89C52RC 没有硬件 PWM 模块（那是 STC12 的 PCA）。
 * 只能在定时器 0 的 100us 中断里数拍子，比占空比决定输出高低。
 *
 * 【频率与分辨率的取舍】定时器固定 100us 时：
 *   PWM_PERIOD_TICKS = 100 -> 10ms 周期 = 100Hz，占空比 100 级（1% 一档）
 *   PWM_PERIOD_TICKS = 50  -> 5ms  周期 = 200Hz，占空比 50 级（2% 一档）
 *   PWM_PERIOD_TICKS = 20  -> 2ms  周期 = 500Hz，占空比 20 级（5% 一档）
 * 频率越高电机越顺（力矩脉动小），但分辨率越低。100Hz 在 TT130 上是否有明显
 * 抖动，需要上车实测；先用 100。
 *
 * 【输出极性】占空比期间输出高电平。接 ULN2003 / TB6612 都是高电平导通。
 */
#ifndef HAL_PWM_H
#define HAL_PWM_H

#define PWM_CH_A   0
#define PWM_CH_B   1

void pwm_init(void);

/* duty: 0~100（%）。超过 100 按 100 算 */
void pwm_set_duty(unsigned char ch, unsigned char duty);

/*
 * 定时器 0 中断里必须调用（每 100us 一次）。
 * 推进 PWM 相位并刷新两路输出引脚。
 */
void pwm_tick(void);

#endif /* HAL_PWM_H */
