/*
 * pwm_calc.h —— PWM 占空比换算（纯函数，PC 可测）
 *
 * ⚠️ 这个文件【不能】include reg52.h、pinout.h 或任何带 sbit 的头，
 *    否则 PC 端单元测试编译不过。纯 C、零寄存器。
 */
#ifndef HAL_PWM_CALC_H
#define HAL_PWM_CALC_H

/*
 * 百分数 -> tick 数（四舍五入）。
 *
 *   percent : 0~100，超过 100 按 100 算
 *   period  : PWM 周期总 tick 数（1~255）
 *   返回    : 0 ~ period
 *
 * 【为什么需要这个函数】
 * 旧代码在定时器中断里直接拿百分数和相位计数比较：
 *     PIN_PWM_A = (s_cnt < s_duty[0]) ? 1 : 0;
 * s_cnt 的范围是 0 ~ period-1，只有 period == 100 时两者才同量纲。
 * period 一改成 50，percent=50 就让 "s_cnt < 50" 恒成立 -> 50% 变 100%。
 * （2026-12-17 Codex 复核发现的 bug。）
 *
 * 【为什么抽成纯函数】
 * 换算规则是"容易写错、但可以完全验证"的那类逻辑。
 * 放进 hal/pwm.c 就被 reg52.h 绑死，PC 测不了；
 * 抽出来就能用单元测试覆盖边界（0%、100%、超 100%、各种 period）。
 */
unsigned char pwm_percent_to_ticks(unsigned char percent, unsigned char period);

#endif /* HAL_PWM_CALC_H */
