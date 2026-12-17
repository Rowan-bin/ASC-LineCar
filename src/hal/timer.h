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
 *
 * ⚠️ 主循环【不要直接清零它】：读判断和清零之间若来一次中断，那次计数会被吞掉。
 *    正式调度请用下面的 g_ctrl_flag。
 */
extern volatile unsigned char g_tick_100us;

/*
 * 10ms 控制周期标志：中断里每 CTRL_TICKS 次置 1，主循环看到就清零并跑一拍。
 *
 * 【为什么不用 g_tick_100us 直接判断】
 * g_tick_100us 是中断自增的，主循环若写它就会和中断抢。
 * g_ctrl_flag 只由中断置 1、主循环清 0，方向单一，竞态窗口小得多。
 *
 * ⚠️ 残留竞态：主循环"读到 1"和"写 0"之间若中断又置 1，会丢一个周期。
 *    只要主循环一拍的耗时 < 10ms 就不会发生（实测本固件远小于此）。
 *    要彻底消除得在读写时关中断，但那样会让软件 PWM 在这几条指令里停更，
 *    对 100Hz 的 PWM 来说代价大于收益。
 */
extern volatile unsigned char g_ctrl_flag;

#endif /* HAL_TIMER_H */
