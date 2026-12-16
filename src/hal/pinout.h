/*
 * pinout.h —— 引脚分配（Keil C51 专用）
 *
 * ⚠️ 这个文件 include 了 reg52.h 并用了 sbit，PC 上编译不了。
 *    所以 src/algo/ 和 test/ 都不 include 它 —— algo 层是纯 C，
 *    靠参数拿数据，不知道引脚的存在。
 */
#ifndef HAL_PINOUT_H
#define HAL_PINOUT_H

#include <reg52.h>

/*
 * 板型选择
 *   BOARD_DEMO  普中 51 实验板
 *               ULN2003 的 IN1~IN4 接 P1.0~P1.3，电机接 J47 端子的 5V + O1~O4。
 *               集电极开路输出，只能单向转，没有 H 桥。
 *   BOARD_MAIN  主控板 STC89C52RC DEMO BOARD
 *               排针干净，没有板载外设占用，可以接 TB6612 做正反转。
 */
#define BOARD_DEMO   1
#define BOARD_MAIN   2

#ifndef BOARD
#define BOARD        BOARD_DEMO
#endif

#if BOARD == BOARD_DEMO

/*
 * P1.0~P1.3 已被 ULN2003 占用（普中板出厂接法）。
 * PWM 输出到 IN1 -> OUT1 -> J47 的 O1。
 */
sbit PIN_PWM_A = P1^0;
sbit PIN_PWM_B = P1^1;

/*
 * 实验板没有 H 桥，下面这五个脚用不上。
 * 接到空闲脚（P1.4~P1.7 不被 ULN2003 占用，P3.4 不被独立按键占用），
 * 保持 motor.c 的逻辑完整，实验板上它们只是空转。
 */
sbit PIN_AIN1  = P1^4;
sbit PIN_AIN2  = P1^5;
sbit PIN_BIN1  = P1^6;
sbit PIN_BIN2  = P1^7;
sbit PIN_STBY  = P3^4;

#elif BOARD == BOARD_MAIN

/*
 * 主控板规划（左侧排针 P1.0~P1.7 + 右侧排针 P2.0~P2.7）
 *   探头 3 路 -> P1.0/P1.1/P1.2  （换成 STC12 后这 3 个脚正好是 ADC0~2）
 *   硬件 PWM -> P1.3/P1.4        （换成 STC12 后这 2 个脚正好是 CCP0/CCP1）
 *   方向/使能 -> P1.5~P1.7, P2.0~P2.2
 */
sbit PIN_PWM_A = P1^3;
sbit PIN_PWM_B = P1^4;
sbit PIN_AIN1  = P1^5;
sbit PIN_AIN2  = P1^6;
sbit PIN_BIN1  = P1^7;
sbit PIN_BIN2  = P2^0;
sbit PIN_STBY  = P2^1;

#else
#error "BOARD must be BOARD_DEMO or BOARD_MAIN"
#endif

#endif /* HAL_PINOUT_H */
