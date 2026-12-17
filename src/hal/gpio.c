/*
 * gpio.c —— 探头读取 + 按键扫描（寄存器层）
 *
 * 按键的边沿判定逻辑在 key_calc.c（纯函数，有单元测试覆盖
 * "上电时按键恰好处在按下状态"这种误发车场景）。
 * 这个文件只负责读引脚。
 */
#include "gpio.h"
#include "key_calc.h"
#include "pinout.h"
#include "config.h"

#ifndef KEY_ACTIVE_LEVEL
#define KEY_ACTIVE_LEVEL   0      /* 2026-12-17 实验板实测确认：按下接地（低电平有效） */
#endif

static key_state_t s_key;

void gpio_init(void)
{
    /*
     * P3 / P1 都是准双向口，内部有上拉。
     * 悬空时读到高电平 —— 探头没接时会被判成"全不压线"（丢线），
     * 这正好触发安全停车，不会让车乱跑。
     */
    key_state_init(&s_key, (unsigned char)PIN_KEY_START, KEY_ACTIVE_LEVEL);
}

sensor_mask_t gpio_read_sensors(void)
{
    sensor_mask_t m;
    unsigned char l, c, r;

    l = (unsigned char)PIN_SENSOR_L;
    c = (unsigned char)PIN_SENSOR_C;
    r = (unsigned char)PIN_SENSOR_R;

#if SENSOR_ACTIVE_LEVEL == 0
    /* 低电平压线：读到 0 才是压线，取反 */
    m = (sensor_mask_t)((l ? 0 : 0x01) | (c ? 0 : 0x02) | (r ? 0 : 0x04));
#else
    /* 高电平压线：读到 1 就是压线 */
    m = (sensor_mask_t)((l ? 0x01 : 0) | (c ? 0x02 : 0) | (r ? 0x04 : 0));
#endif

    return m;
}

int gpio_key_pressed(void)
{
    return key_state_step(&s_key, (unsigned char)PIN_KEY_START, KEY_ACTIVE_LEVEL);
}
