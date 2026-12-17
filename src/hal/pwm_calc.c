/*
 * pwm_calc.c —— PWM 占空比换算（纯函数，PC 可测）
 */
#include "pwm_calc.h"

unsigned char pwm_percent_to_ticks(unsigned char percent, unsigned char period)
{
    unsigned int ticks;

    if (percent > 100) {
        percent = 100;
    }

    /*
     * 四舍五入：+50 再除 100。
     *   percent=50, period=100 -> (5000+50)/100  = 50
     *   percent=50, period=50  -> (2500+50)/100  = 25
     *   percent=33, period=50  -> (1650+50)/100  = 17
     *
     * ⚠️ percent * period 最大 100 x 255 = 25500，加 50 后 25550，
     *    没超 unsigned int（65535），不会溢出。
     */
    ticks = ((unsigned int)percent * (unsigned int)period + 50u) / 100u;

    if (ticks > (unsigned int)period) {
        ticks = (unsigned int)period;
    }

    return (unsigned char)ticks;
}
