/*
 * motor.h —— 把 car_fsm 的抽象输出翻译成 TB6612 的硬件动作
 *
 * car_fsm 只知道"左轮 -60%、右轮 80%"这种抽象量，不碰寄存器。
 * 这个模块负责把它变成：
 *   - 方向引脚（AIN1/AIN2、BIN1/BIN2）的高低组合
 *   - PWM 占空比
 *   - STBY 使能
 *
 * 【TB6612 的 IN1/IN2 组合】
 *   10 = 正转
 *   01 = 反转
 *   00 = 滑行（输出高阻，电机靠惯性转）
 *   11 = 短接制动（两个下管导通，电机快速停）
 */
#ifndef HAL_MOTOR_H
#define HAL_MOTOR_H

void motor_init(void);

/*
 * left_pwm / right_pwm : -100..100，正=正转，负=反转，0=停
 * brake               : 1=短接制动（IN1=IN2=1，PWM 拉满）
 * drive_enable        : 0=失能（STBY 拉低，电机不转），1=使能
 *
 * ⚠️ drive_enable=0 时会把两路 PWM 也清零，避免 STBY 拉低期间
 *    方向引脚悬着、电机靠残余信号乱动。
 */
void motor_apply(int left_pwm, int right_pwm, int brake, int drive_enable);

#endif /* HAL_MOTOR_H */
