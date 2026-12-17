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
/*
 * ⚠️ 默认【车用 BOARD_MAIN】。2026-12-17 从 BOARD_DEMO 改过来。
 *
 * 【为什么】实验板已经验证完（定时器 / 状态机 / PWM 三项），重心转到主控板。
 * 如果默认还是 BOARD_DEMO，直接烧到主控板会出事：
 *   - P1.0 / P1.1 被当成 PWM 输出（实验板 ULN2003 的接法）
 *   - main.c 里的 LED 显示代码会【整口写 P2】，
 *     而主控板的 P2.0 / P2.1 是 BIN2 / STBY —— 会误动电机
 *   （Codex 2026-12-17 复核时专门警告过这一点。）
 *
 * 【要烧实验板时】把下面改成 BOARD_DEMO 再编译。
 */
#define BOARD        BOARD_MAIN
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

/*
 * 探头输入 —— 放 P3.5~P3.7。
 * ⚠️ 为什么不用 P1.4~P1.7：那几个脚已经被方向控制占用了（虽然实验板用不上，
 *    但 pinout 要保持两套板子的逻辑一致，避免以后改一处忘另一处）。
 * ⚠️ P3.0~P3.3 被独立按键 K1~K4 占用，不能用。
 *
 * 【极性】SENSOR_ACTIVE_LEVEL（config.h）= 0 表示"低电平压线"。
 *   ⚠️ 这是【假设】，TCRT5000 到货后必须实测（见 docs/14 痛点 P2）。
 *   悬空时 P3 是准双向口，内部上拉 -> 读到高电平 -> 按低电平压线约定则全 0 = 丢线。
 */
sbit PIN_SENSOR_L = P3^5;
sbit PIN_SENSOR_C = P3^6;
sbit PIN_SENSOR_R = P3^7;

/*
 * 发车按键 —— 用 K3（P3.2）。
 * ⚠️ 为什么不用 K1/K2：它们接 P3.0/P3.1，是串口线，按下会拉低串口影响烧录。
 *
 * 【极性】⚠️ 板载按键的极性【没有依据】，代码里用 KEY_ACTIVE_LEVEL 占位。
 *   普中板常见做法是按键一端接地、另一端靠内部上拉 -> 按下为低。
 *   必须实测确认：上电不按是什么电平、按下是什么电平。
 */
sbit PIN_KEY_START = P3^2;

#elif BOARD == BOARD_MAIN

/*
 * 主控板规划（左侧排针 P1.0~P1.7 + 右侧排针 P2.0~P2.7）
 *   探头 3 路 -> P1.0/P1.1/P1.2  （换成 STC12 后这 3 个脚正好是 ADC0~2）
 *   硬件 PWM -> P1.3/P1.4        （换成 STC12 后这 2 个脚正好是 CCP0/CCP1）
 *   方向/使能 -> P1.5~P1.7, P2.0~P2.2
 *
 * ⚠️ 探头脚 P1.0/P1.1 待确认：主控板左侧排针上方有 RX/TX 两个 LED，
 *    如果它们占用 P1.0/P1.1，探头要换位置（见 docs/14 痛点 P8）。
 */
sbit PIN_PWM_A = P1^3;
sbit PIN_PWM_B = P1^4;
sbit PIN_AIN1  = P1^5;
sbit PIN_AIN2  = P1^6;
sbit PIN_BIN1  = P1^7;
sbit PIN_BIN2  = P2^0;
sbit PIN_STBY  = P2^1;

sbit PIN_SENSOR_L = P1^0;
sbit PIN_SENSOR_C = P1^1;
sbit PIN_SENSOR_R = P1^2;

/*
 * 发车按键 —— 用的是外接按键模块（创造迷 SND178，3 针，按下输出高）。
 * ⚠️ 引脚待定：主控板还没确认哪个脚空闲（右侧排针 P2.2~P2.7 候选）。
 *    占位先放 P2.2，接线前必须改。
 */
sbit PIN_KEY_START = P2^2;

#else
#error "BOARD must be BOARD_DEMO or BOARD_MAIN"
#endif

#endif /* HAL_PINOUT_H */
