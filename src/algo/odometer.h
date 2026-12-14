/*
 * odometer.h —— 里程估算
 *
 * 纯逻辑，零寄存器访问。
 *
 * 【无编码器时的做法】按占空比线性估速：speed = SPEED_MM_S_AT_FULL * |pwm| / 100。
 * 这是近似：电池电压下降会让实际速度变慢（8.4V -> 7.4V 约 -12%），
 * 所以终点停车会有误差——参考赛道容差 500mm，够用但余量不大。
 *
 * 【有编码器时】hal 层把真实速度传进来即可，接口不变。
 */
#ifndef ODOMETER_H
#define ODOMETER_H

typedef struct {
    float dist_mm;      /* 累计里程 */
    float speed_mm_s;   /* 当前估计线速度 */
} odometer_t;

void odometer_reset(odometer_t *o);

/*
 * 走一拍。
 *   pwm_percent  左右轮平均占空比（0~100，取绝对值）
 *   mm_s_at_full 占空比 100% 时的线速度（mm/s），来自 config.h
 *   dt           本拍时长（秒）
 */
void odometer_step(odometer_t *o, int pwm_percent, float mm_s_at_full, float dt);

#endif /* ODOMETER_H */
