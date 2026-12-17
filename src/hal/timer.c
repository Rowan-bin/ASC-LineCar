/*
 * timer.c —— 定时器 0，模式 1（16 位手动重装），100us 中断一次
 *
 * 寄存器说明（reg52.h）：
 *   TMOD  bit3-0 是 T0 的模式位，置 0x01 = 模式 1（16 位定时器）
 *   TH0/TL0  16 位计数初值，溢出时置 TF0 触发中断
 *   ET0   T0 中断使能
 *   TR0   T0 运行控制
 *   EA    总中断使能
 */
#include "timer.h"
#include "pwm.h"
#include "config.h"
#include <reg52.h>

volatile unsigned char g_tick_100us = 0;
volatile unsigned char g_ctrl_flag = 0;

/* 10ms 周期的分频计数（中断里自增，满 CTRL_TICKS 置标志） */
static unsigned char s_ctrl_cnt = 0;

void timer0_init(void)
{
    TMOD = (TMOD & 0xF0) | 0x01;              /* 只改 T0 的低 4 位，T1 保持原样 */

    TH0 = (unsigned char)(T0_RELOAD >> 8);
    TL0 = (unsigned char)(T0_RELOAD & 0xFF);

    g_tick_100us = 0;
    g_ctrl_flag = 0;
    s_ctrl_cnt = 0;

    ET0 = 1;
    TR0 = 1;
    EA = 1;
}

/*
 * 定时器 0 中断服务函数。
 * `interrupt 1` 是 Keil C51 扩展关键字，1 = 定时器 0（TF0）。
 *
 * ⚠️ 重装必须放在函数最前面：中断响应 + 现场保护已经花掉十几个机器周期，
 *    越晚重装，每次的周期误差越大。
 * ⚠️ 模式 1 不会自动重装，不重装的话下次溢出要等 65536 个机器周期（71ms）。
 */
void timer0_isr(void) interrupt 1
{
    TH0 = (unsigned char)(T0_RELOAD >> 8);
    TL0 = (unsigned char)(T0_RELOAD & 0xFF);

    g_tick_100us++;

    /*
     * 软件 PWM 靠这个心跳推进。
     * ⚠️ 中断里每 100us 都要跑一次，所以 pwm_tick() 必须很轻 ——
     *    只做自增和两次比较，不要在里面做除法或浮点。
     */
    pwm_tick();

    /* 每 CTRL_TICKS 次（= 10ms）通知主循环跑一拍 */
    s_ctrl_cnt++;
    if (s_ctrl_cnt >= CTRL_TICKS) {
        s_ctrl_cnt = 0;
        g_ctrl_flag = 1;
    }
}
