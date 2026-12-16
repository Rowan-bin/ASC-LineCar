/*
 * timer.h —— 定时器 0：100us 中断
 *
 * 这是整个固件的心跳：
 *   - 软件 PWM 靠它（每 100us 比一次占空比）
 *   - 10ms 控制周期靠它（数 100 次调一次 car_step）
 *
 * 【为什么是 100us 而不是 10ms】
 * PWM 周期要远小于控制周期才能输出平滑的占空比。
 * 100us 中断 -> PWM 周期 100 tick = 10ms = 100Hz（当前 config.h 的 PWM_PERIOD_TICKS）。
 * 频率/分辨率的取舍见 config.h 的 PWM_PERIOD_TICKS 注释。
 */
#ifndef HAL_TIMER_H
#define HAL_TIMER_H

/* 启动定时器 0（模式 1，16 位手动重装），开中断 */
void timer0_init(void);

/*
 * 中断里自增的计数，0~255 溢出回绕。
 * ⚠️ 必须在中断里改、主循环里读，所以声明 volatile ——
 *    否则 C51 会把它优化成寄存器副本，主循环永远读到 0。
 */
extern volatile unsigned char g_tick_100us;

#endif /* HAL_TIMER_H */
