/*
 * motor.c —— TB6612 驱动层
 *
 * 【为什么方向和 PWM 分开写两遍，不用函数传 sbit】
 * Keil C51 的 sbit 是位寻址变量，不能作为函数参数传递。
 * 用宏传 sbit 会在同一个函数里重复声明临时变量，所以直接展开写两遍，
 * 反而最不容易出错。
 *
 * 【⚠️ STBY 的逻辑可能需要反相】
 *
 * 【已实测】TB6612 的 STBY 到 GND 实测 0.2 MΩ（200kΩ），内部下拉确实存在
 *   （2026-12-16 万用表实测）。
 * 【未实测·仅推断】STC89C52 准双向口输出高电平的驱动能力按 datasheet 典型值
 *   约 50uA，与 200kΩ 下拉分压后 STBY 约 3.3V，落在 1.5~3.5V 的不确定区，
 *   电机可能抖一下。
 *   ⚠️ 50uA 和 3.3V 都【没有实测依据】，是推断。上车后必须实测：
 *      上电 10 次、按复位 10 次，看电机有没有抖。
 *      （Codex 2026-12-16 复核时指出的就是这一点——我原先把 3.3V 说成了确定值。）
 *
 * 这里按【正逻辑】写：PIN_STBY = 1 使能，0 失能。
 * 如果实测发现上电瞬间电机误转，有两个解法：
 *   1. 加 NPN 三极管反相驱动（MCU -> 1k -> 基极；发射极 -> GND；
 *      集电极 -> STBY；STBY -> 10k -> 5V），同时把下面两处 1/0 对调
 *   2. 改用主控板的其他引脚
 * 单纯加 10k 下拉不行：下拉要吃 0.5mA，而准双向口只能给 50uA，
 * 拉不高，电机永远启动不了。
 */
#include "motor.h"
#include "pwm.h"
#include "pinout.h"

void motor_init(void)
{
    PIN_STBY = 0;      /* 失能：上电后电机必须保持静止 */
    PIN_AIN1 = 0;
    PIN_AIN2 = 0;
    PIN_BIN1 = 0;
    PIN_BIN2 = 0;

    pwm_set_duty(PWM_CH_A, 0);
    pwm_set_duty(PWM_CH_B, 0);
}

void motor_apply(int left_pwm, int right_pwm, int brake, int drive_enable)
{
    unsigned char duty;

    if (!drive_enable) {
        /* 失能：STBY 拉低，同时清空 PWM 和方向，电机不可能动 */
        PIN_STBY = 0;
        PIN_AIN1 = 0;
        PIN_AIN2 = 0;
        PIN_BIN1 = 0;
        PIN_BIN2 = 0;
        pwm_set_duty(PWM_CH_A, 0);
        pwm_set_duty(PWM_CH_B, 0);
        return;
    }

    PIN_STBY = 1;

    /* ---- A 路（左轮）---- */
    if (brake) {
        PIN_AIN1 = 1;
        PIN_AIN2 = 1;              /* 11 = 短接制动 */
        duty = 100;                /* 制动要满占空比，否则短接不充分 */
    } else if (left_pwm > 0) {
        PIN_AIN1 = 1;
        PIN_AIN2 = 0;              /* 10 = 正转 */
        duty = (unsigned char)left_pwm;
    } else if (left_pwm < 0) {
        PIN_AIN1 = 0;
        PIN_AIN2 = 1;              /* 01 = 反转 */
        duty = (unsigned char)(-left_pwm);
    } else {
        PIN_AIN1 = 0;
        PIN_AIN2 = 0;              /* 00 = 滑行 */
        duty = 0;
    }
    pwm_set_duty(PWM_CH_A, duty);

    /* ---- B 路（右轮）---- */
    if (brake) {
        PIN_BIN1 = 1;
        PIN_BIN2 = 1;
        duty = 100;
    } else if (right_pwm > 0) {
        PIN_BIN1 = 1;
        PIN_BIN2 = 0;
        duty = (unsigned char)right_pwm;
    } else if (right_pwm < 0) {
        PIN_BIN1 = 0;
        PIN_BIN2 = 1;
        duty = (unsigned char)(-right_pwm);
    } else {
        PIN_BIN1 = 0;
        PIN_BIN2 = 0;
        duty = 0;
    }
    pwm_set_duty(PWM_CH_B, duty);
}
