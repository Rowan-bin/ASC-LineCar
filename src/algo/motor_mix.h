/*
 * motor_mix.h —— 差速混合 + 软启动 + 换向过零
 *
 * 纯逻辑，零寄存器访问，PC 可测。
 *
 * 【方向约定】与 line_sensor 一致：
 *   diff > 0 = 需要右转 = 左轮快、右轮慢
 *   diff < 0 = 需要左转 = 右轮快、左轮慢
 */
#ifndef MOTOR_MIX_H
#define MOTOR_MIX_H

typedef struct {
    int left;    /* -100..100，负 = 反转 */
    int right;
} motor_cmd_t;

/* 软启动 / 换向过零的状态 */
typedef struct {
    int cur_left;
    int cur_right;
    int ramp;    /* 每个控制周期允许的最大变化量 */
} motor_slew_t;

/*
 * 差速混合：base 基础占空比，diff 差速量（PID 输出）。
 * 结果已限幅到 ±MOTOR_PWM_MAX。
 */
void motor_mix(int base, int diff, int pwm_max, motor_cmd_t *out);

/* 初始化斜坡状态：当前输出 0，每周期最多变 ramp */
void motor_slew_init(motor_slew_t *s, int ramp);

/*
 * 让当前输出朝目标逼近一步（软启动），并保证【换向时先过零】。
 * 电机从正转直接切反转会有大电流冲击和抖动，所以异号时本步最多走到 0。
 */
void motor_slew_step(motor_slew_t *s, const motor_cmd_t *target, motor_cmd_t *out);

#endif /* MOTOR_MIX_H */
