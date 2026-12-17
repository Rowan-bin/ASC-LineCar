/*
 * key_calc.c —— 按键边沿检测（纯函数，PC 可测）
 *
 * 【为什么要"armed"这一层】
 * 2026-12-17 实验板实测：上电瞬间电机自己转起来，违反"上电静止"（罚 20s）。
 * 根因有两层：
 *   1. 旧代码的 s_key_prev 存的是【原始电平】，却和换算后的 active 比较 ——
 *      上电时引脚若读到 0，active=1、s_key_prev=0，立刻被判"刚按下"。
 *   2. 即使修好第 1 点，上电时按键若恰好是"按下"状态（引脚悬空、接触不良），
 *      第一次调用仍然会触发。
 *
 * 所以判定条件是「已确认过松开」且「上一拍没按」，两个条件缺一不可。
 */
#include "key_calc.h"

/* 原始电平 -> "1 = 按下"，屏蔽极性差异 */
static unsigned char to_active(unsigned char raw, unsigned char active_level)
{
    return (active_level == 0) ? (unsigned char)(raw ? 0 : 1)
                               : (unsigned char)(raw ? 1 : 0);
}

void key_state_init(key_state_t *ks, unsigned char raw, unsigned char active_level)
{
    unsigned char active;

    active = to_active(raw, active_level);

    ks->prev = active;
    ks->armed = (unsigned char)(active ? 0 : 1);
}

int key_state_step(key_state_t *ks, unsigned char raw, unsigned char active_level)
{
    unsigned char active;
    unsigned char pressed;

    active = to_active(raw, active_level);

    if (!active) {
        /* 松开：武装，等待下一次按下 */
        ks->armed = 1;
        ks->prev = 0;
        return 0;
    }

    /* 按下：只有"已武装 且 上一拍没按"才算一次触发 */
    pressed = (unsigned char)(ks->armed && !ks->prev);

    ks->prev = 1;
    if (pressed) {
        ks->armed = 0;      /* 触发后必须重新松开，按住不放不会反复发车 */
    }

    return (int)pressed;
}
