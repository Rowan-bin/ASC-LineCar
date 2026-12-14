/*
 * vehicle.c —— 差速车运动学 + 探头（PC 仿真用）
 */
#include <math.h>
#include "vehicle.h"
#include "track.h"

void vehicle_init(vehicle_t *v, float x, float y, float theta,
                  float wheelbase, float mm_s_at_full,
                  float sensor_ahead, float sensor_spacing)
{
    v->x = x;
    v->y = y;
    v->theta = theta;
    v->wheelbase = wheelbase;
    v->mm_s_at_full = mm_s_at_full;
    v->speed_scale = 1.0f;
    v->sensor_ahead = sensor_ahead;
    v->sensor_spacing = sensor_spacing;
    v->sensor_count = 3;
    v->real_dist_mm = 0.0f;
    v->v_last = 0.0f;

    v->v_left = 0.0f;
    v->v_right = 0.0f;
    v->accel = 4000.0f;        /* 电机响应很快，但齿轮箱有惯量 */
    v->brake_decel = 8000.0f;  /* TB6612 短接制动 */
}

static float approach_speed(float cur, float target, float up, float down, float dt)
{
    float delta;
    float limit;

    delta = target - cur;
    limit = ((delta >= 0.0f) ? up : down) * dt;
    if (delta >  limit) delta =  limit;
    if (delta < -limit) delta = -limit;
    return cur + delta;
}

void vehicle_step(vehicle_t *v, int left_pwm, int right_pwm, int brake, float dt)
{
    float tl, tr, lin, ang;
    float down;

    tl = v->mm_s_at_full * v->speed_scale * (float)left_pwm  / 100.0f;
    tr = v->mm_s_at_full * v->speed_scale * (float)right_pwm / 100.0f;

    /* 刹车时用更大的减速度；正常调速时电机反向也能快速减速 */
    down = (brake ? v->brake_decel : v->accel);

    v->v_left  = approach_speed(v->v_left,  tl, v->accel, down, dt);
    v->v_right = approach_speed(v->v_right, tr, v->accel, down, dt);

    lin = (v->v_left + v->v_right) / 2.0f;

    /*
     * ⚠️ 符号陷阱：赛道坐标系 y 轴向下（屏幕坐标），不是数学坐标系。
     * 车头朝 +x 时，车的左手边是屏幕上方（-y）。
     * 物理上"左轮快 -> 车右转 -> 车头转向屏幕下方 -> theta 增大"，
     * 所以这里必须是 (vl - vr)，写成教科书里的 (vr - vl) 会让车往反方向转。
     */
    ang = (v->v_left - v->v_right) / v->wheelbase;

    v->x += lin * (float)cos((double)v->theta) * dt;
    v->y += lin * (float)sin((double)v->theta) * dt;
    v->theta += ang * dt;

    v->real_dist_mm += lin * dt;
    v->v_last = lin;
}

sensor_mask_t vehicle_read_sensors(const vehicle_t *v)
{
    sensor_mask_t m;
    int i;
    float lateral, px, py, c, s;

    m = 0;
    c = (float)cos((double)v->theta);
    s = (float)sin((double)v->theta);

    for (i = 0; i < v->sensor_count; i++) {
        if (v->sensor_count == 2) {
            /* 2 路骑线布局：两探头对称跨在线两侧，间距 = sensor_spacing */
            lateral = ((i == 0) ? -0.5f : 0.5f) * v->sensor_spacing;
        } else {
            lateral = (float)(i - 1) * v->sensor_spacing;   /* 左=-s 中=0 右=+s */
        }
        px = v->x + v->sensor_ahead * c - lateral * s;
        py = v->y + v->sensor_ahead * s + lateral * c;
        if (track_is_on_line(px, py)) {
            m |= (sensor_mask_t)(1 << i);
        }
    }
    return m;
}

float vehicle_center_error(const vehicle_t *v)
{
    return track_dist_to_line(v->x, v->y);
}
