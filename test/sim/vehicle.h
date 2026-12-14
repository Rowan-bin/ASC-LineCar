/*
 * vehicle.h —— 差速三轮车的运动学 + 探头模型（仅 PC 仿真用）
 *
 * 坐标系与赛道一致：x 向右，y 向下。
 * 朝向角 theta：车头方向，atan2(dy, dx)。左转 -> theta 减小，右转 -> theta 增大。
 *
 * 【速度模型】线速度与占空比成正比：v = mm_s_at_full * pwm / 100。
 * 真实车上还受电池电压影响，仿真里用 speed_scale 模拟（例如 0.88 = 电压下降 12%）。
 */
#ifndef VEHICLE_H
#define VEHICLE_H

#include "line_sensor.h"

typedef struct {
    float x, y, theta;

    float wheelbase;       /* 两驱动轮间距 mm */
    float mm_s_at_full;    /* 占空比 100% 的线速度 mm/s */
    float speed_scale;     /* 速度修正（模拟电池电压下降），1.0 = 标称 */

    float sensor_ahead;    /* 探头排距车中心多远 mm */
    float sensor_spacing;  /* 相邻探头间距 mm */
    int   sensor_count;    /* 探头数量：2 或 3 */

    float real_dist_mm;    /* 真实行驶里程（仿真真值） */
    float v_last;          /* 上一拍线速度 */

    /* ---- 惯性：轮速不会瞬间跳变 ---- */
    float v_left;          /* 当前左轮线速度 mm/s */
    float v_right;
    float accel;           /* 加速 / 电机反向减速 mm/s^2 */
    float brake_decel;     /* 刹车（短接制动）减速度 mm/s^2 */
} vehicle_t;

void vehicle_init(vehicle_t *v, float x, float y, float theta,
                  float wheelbase, float mm_s_at_full,
                  float sensor_ahead, float sensor_spacing);

/* 按左右占空比走一拍；brake=1 表示 TB6612 短接制动 */
void vehicle_step(vehicle_t *v, int left_pwm, int right_pwm, int brake, float dt);

/* 读 3 路探头：返回 bit0=左 bit1=中 bit2=右，1=压线 */
sensor_mask_t vehicle_read_sensors(const vehicle_t *v);

/* 车中心到赛道中心线的距离 */
float vehicle_center_error(const vehicle_t *v);

#endif /* VEHICLE_H */
