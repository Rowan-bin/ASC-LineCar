/*
 * main.c —— 第三阶段：验证软件 PWM（实验板，电机接 J47）
 *
 * 【接线】电机两条线：一条接 J47 最下面的 5V，另一条接它上面的 O1。
 *
 * 【现象】占空比每 3 秒升一档，循环：
 *
 *   档位  占空比  LED 点亮个数  电机
 *   ----  ------  ------------  ------
 *    0      0%      全灭        停
 *    1     30%      2 个        慢转
 *    2     50%      4 个        中速
 *    3     70%      6 个        快速
 *    4    100%      8 个        全速
 *
 * 【为什么从 30% 起步、每档跨 20~30%】
 *   2026-12-17 实测：20% 和 40% 肉眼几乎看不出转速差，而且低占空比下
 *   小电机起动转矩不足，容易嗡嗡响却不转。从 30% 起步、档间跨度拉大才明显。
 *
 *   ⚠️ 这条经验对实车同样适用：config.h 里的 SPEED_MIN = 20 是在仿真里定的，
 *      TT130 上的最低起动占空比必须实测，很可能要上调 —— 否则弯道降速时
 *      内轮会堵转。这条记进 docs/08-开发日志.md 的待测项。
 *
 * 【示波器】探头接 P1.0，频率 = 1 / (PWM_PERIOD_TICKS x 100us) = 100 Hz。
 *
 * 【判读】
 *   电机完全不动     -> 查 J47 接线（5V 和 O1 别接反），或换 O2/O3/O4 试，
 *                        再不行就是 P1.0 拉电流不够（改推挽输出）
 *   一直全速         -> PWM 没起作用，pwm_tick 没被中断调用
 *   转速不随档位变   -> pwm_set_duty 没生效
 *   LED 不变但电机转 -> 主循环正常，只是 LED 不在 P2
 */
#include "config.h"
#include "hal/timer.h"
#include "hal/pwm.h"
#include <reg52.h>

/*
 * 占空比阶梯（%）。
 * `code` 是 Keil C51 扩展关键字，把数组放进程序空间不占 RAM。
 * （所以 main.c 只能在 C51 下编译，PC 测试不 include 它）
 */
static unsigned char code DUTY_TABLE[5] = { 0, 30, 50, 70, 100 };

#define N_STEPS      5
#define HOLD_TICKS   300     /* 每档保持 300 x 10ms = 3 秒 */

void main(void)
{
    unsigned char step;
    unsigned char duty;
    unsigned char led;
    unsigned int  hold;

    P2 = 0xFF;              /* 共阳 LED，高电平灭 -> 先全灭 */
    timer0_init();
    pwm_init();

    step = 0;
    hold = 0;

    while (1) {
        /* 100 x 100us = 10ms */
        if (g_tick_100us >= 100) {
            g_tick_100us = 0;

            hold++;
            if (hold >= HOLD_TICKS) {
                hold = 0;

                step++;
                if (step >= N_STEPS) {
                    step = 0;
                }

                duty = DUTY_TABLE[step];
                pwm_set_duty(PWM_CH_A, duty);

                /*
                 * LED 点亮个数 = 档位序号 x 2（共阳：低电平亮）。
                 *   step=1 -> ~(2^2 - 1) = 0xFC -> 亮 2 个
                 *   step=4 -> ~(2^8 - 1) = 0x00 -> 亮 8 个
                 */
                if (step == 0) {
                    led = 0xFF;
                } else {
                    led = (unsigned char)~((1u << (step * 2)) - 1u);
                }
                P2 = led;
            }
        }
    }
}
