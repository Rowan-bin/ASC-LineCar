/*
 * gpio.h —— 探头读取 + 按键扫描
 *
 * 【为什么不直接读 P3/P1 的整口】
 * 引脚可能不连续（实验板探头在 P3.5~P3.7，主控板在 P1.0~P1.2），
 * 直接读整口再做掩码，容易把别的功能脚的状态混进来。
 * 逐位读 sbit 最不容易错，代价只是几条指令。
 */
#ifndef HAL_GPIO_H
#define HAL_GPIO_H

#include "line_sensor.h"

void gpio_init(void);

/*
 * 读 3 路探头，返回 line_sensor.h 约定的掩码：
 *   bit0 = 左  bit1 = 中  bit2 = 右  1 = 压线
 *
 * 极性由 config.h 的 SENSOR_ACTIVE_LEVEL 决定：
 *   0 = 低电平压线（多数 TCRT5000 模块）
 *   1 = 高电平压线
 * ⚠️ 这个值是【假设】，模块到货后必须实测（docs/14 痛点 P2）。
 */
sensor_mask_t gpio_read_sensors(void);

/*
 * 扫描发车按键。
 * 返回 1 = 本拍检测到"刚按下"（上升沿/下降沿，自动按极性处理）。
 *
 * ⚠️ 只在主循环（10ms）里调用，不要在中断里调。
 * ⚠️ 极性 KEY_ACTIVE_LEVEL 是占位值，必须实测（见 pinout.h 注释）。
 */
int gpio_key_pressed(void);

#endif /* HAL_GPIO_H */
