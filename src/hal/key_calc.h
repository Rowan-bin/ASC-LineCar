/*
 * key_calc.h —— 按键边沿检测（纯函数，PC 可测）
 *
 * ⚠️ 这个文件【不能】include reg52.h 或任何带 sbit 的头。
 */
#ifndef HAL_KEY_CALC_H
#define HAL_KEY_CALC_H

typedef struct {
    unsigned char prev;     /* 上一拍"是否按下"（已换算，1 = 按下） */
    unsigned char armed;    /* 是否已确认过一次"松开" */
} key_state_t;

/*
 * 初始化：读当前原始电平建立初始状态。
 *   raw          : 引脚原始电平（0 或 1）
 *   active_level : 0 = 按下接地（低电平有效），1 = 按下输出高
 *
 * 【上电时的处理】若上电瞬间按键恰好是"按下"状态（或引脚悬空漂移），
 * armed 置 0 —— 必须先检测到一次松开，之后才接受按下。
 */
void key_state_init(key_state_t *ks, unsigned char raw, unsigned char active_level);

/*
 * 推进一拍。
 *   返回 1 = 本拍检测到"刚按下"（上升沿，且此前确认过松开）
 *   返回 0 = 其他情况（未按、仍按住、刚松开）
 */
int key_state_step(key_state_t *ks, unsigned char raw, unsigned char active_level);

#endif /* HAL_KEY_CALC_H */
