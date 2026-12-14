/*
 * sim_lap.c —— 整圈仿真（PC 上跑，不进固件）
 *
 * 把 algo 层（car_fsm + line_sensor + pid + motor_mix + odometer）和
 * 赛道几何、车辆运动学接起来，模拟跑完参考赛道一圈，回答四个问题：
 *   1. 能不能跑完？（冲出次数）
 *   2. 一圈实际要多久？（核算探头罚时占比）
 *   3. 十字能不能数到 2 次？
 *   4. 终点能不能停在冲线后 500mm 内？
 *
 * 跑法：test\run_tests.ps1
 */
#include <stdio.h>
#include <math.h>
#include "car_fsm.h"
#include "track.h"
#include "vehicle.h"
#include "config.h"

#define DT              (0.01f)
#define MAX_TICKS       3000            /* 30 秒上限 */
#define CAR_HALF_W_MM   60.0f           /* 车身半宽 */
#define NOSE_AHEAD_MM   40.0f           /* 车头在车中心前方多少 */
#define OFF_TRACK_MM    (CAR_HALF_W_MM + TRACK_HALF_WIDTH_MM)  /* 车身完全离线 */

typedef struct {
    float time_s;
    float real_dist_mm;
    float est_dist_mm;
    int   off_ticks;
    float max_err_mm;
    int   cross_count;
    float stop_x, stop_y;
    float past_p_mm;
    float brake_start_dist;   /* 开始刹车时的真实里程 */
    float brake_dist_mm;      /* 从开始刹车到停稳的真实距离 */
    int   finished;
} lap_result_t;

static int g_trace = 0;

static void run_lap(float speed_scale, lap_result_t *r)
{
    vehicle_t veh;
    car_t car;
    car_cfg_t cfg;
    car_out_t out;
    sensor_mask_t mask;
    int tick;
    float err;
    float nose_x;

    track_init();

    /* 车头对齐起点 P：车中心在 P 后方 NOSE_AHEAD，朝向 +x */
    vehicle_init(&veh, TRACK_P_X - NOSE_AHEAD_MM, TRACK_P_Y, 0.0f,
                 WHEELBASE_MM, SPEED_MM_S_AT_FULL,
                 SENSOR_AHEAD_MM, SENSOR_SPACING_MM);
    veh.speed_scale = speed_scale;

    car_default_cfg(&cfg);
    car_init(&car, &cfg);
    car_start(&car, &cfg);

    r->off_ticks = 0;
    r->max_err_mm = 0.0f;
    r->finished = 0;
    r->brake_start_dist = -1.0f;

    for (tick = 0; tick < MAX_TICKS; tick++) {
        mask = vehicle_read_sensors(&veh);
        car_step(&car, &cfg, mask, DT, &out);
        vehicle_step(&veh, out.left_pwm, out.right_pwm, out.brake, DT);

        if (out.brake && r->brake_start_dist < 0.0f) {
            r->brake_start_dist = veh.real_dist_mm;
        }

        if (g_trace && (tick % 10 == 0)) {
            printf("  t=%5.2f pos=(%5.0f,%5.0f) th=%6.1f mask=%d err=%+.2f L=%4d R=%4d cross=%d st=%d\n",
                   (float)tick * DT, veh.x, veh.y,
                   veh.theta * 180.0f / 3.14159265f, (int)mask,
                   car.last_error, out.left_pwm, out.right_pwm,
                   out.cross_count, (int)out.state);
        }

        err = vehicle_center_error(&veh);
        if (err > r->max_err_mm) {
            r->max_err_mm = err;
        }
        if (err > OFF_TRACK_MM) {
            r->off_ticks++;
        }

        if (out.state == CAR_DONE) {
            r->finished = 1;
            break;
        }
    }

    r->time_s = (float)(tick + 1) * DT;
    r->real_dist_mm = veh.real_dist_mm;
    r->est_dist_mm = out.dist_mm;
    r->cross_count = out.cross_count;
    r->stop_x = veh.x;
    r->stop_y = veh.y;
    nose_x = veh.x + NOSE_AHEAD_MM * (float)cos((double)veh.theta);
    r->past_p_mm = nose_x - TRACK_P_X;
    r->brake_dist_mm = (r->brake_start_dist >= 0.0f)
                       ? (veh.real_dist_mm - r->brake_start_dist) : 0.0f;
}

static int report(const char *title, float speed_scale, lap_result_t *r)
{
    int ok;

    run_lap(speed_scale, r);

    ok = 1;
    if (!r->finished)         ok = 0;
    if (r->off_ticks > 0)     ok = 0;
    if (r->cross_count != 2)  ok = 0;
    if (r->past_p_mm < 0.0f)  ok = 0;                 /* 没冲线就停了 */
    if (r->past_p_mm > STOP_LIMIT_MM) ok = 0;         /* 冲出 500mm */

    printf("\n== %s（速度标定 x%.2f）==\n", title, speed_scale);
    printf("  跑完            : %s  用时 %.2f s\n", r->finished ? "是" : "否（超时）", r->time_s);
    printf("  真实里程        : %.0f mm（赛道一圈 %.0f mm）\n", r->real_dist_mm, track_total_length());
    printf("  估算里程        : %.0f mm（误差 %+.0f mm）\n",
           r->est_dist_mm, r->est_dist_mm - r->real_dist_mm);
    printf("  十字计数        : %d（应为 2）\n", r->cross_count);
    printf("  最大偏离中心线  : %.1f mm（车身完全离线阈值 %.0f mm）\n", r->max_err_mm, OFF_TRACK_MM);
    printf("  离线拍数        : %d\n", r->off_ticks);
    printf("  停车时车头过 P  : %+.0f mm（要求 0 ~ %.0f mm）\n", r->past_p_mm, STOP_LIMIT_MM);
    printf("  实测刹车距离    : %.0f mm（car_fsm 里的 BRAKE_DIST_MM 应填这个值）\n", r->brake_dist_mm);
    printf("  停车位置        : (%.0f, %.0f)\n", r->stop_x, r->stop_y);
    printf("  判定            : %s\n", ok ? "合格" : "不合格");
    return ok;
}

int main(int argc, char **argv)
{
    lap_result_t r;
    int ok1, ok2, ok3;
    int i;

    for (i = 1; i < argc; i++) {
        if (argv[i][0] == '-' && argv[i][1] == 'v') {
            g_trace = 1;
        }
    }

    printf("==== 整圈仿真 ====\n");
    track_init();
    printf("赛道段数 %d，总长 %.0f mm\n", track_seg_count(), track_total_length());
    printf("控制周期 %d ms，探头间距 %.0f mm，轮距 %.0f mm\n",
           CTRL_PERIOD_MS, SENSOR_SPACING_MM, WHEELBASE_MM);

    ok1 = report("标称速度", 1.00f, &r);
    ok2 = report("实际偏慢 5%", 0.95f, &r);
    ok3 = report("实际偏快 5%", 1.05f, &r);

    printf("\n==== 汇总 ====\n");
    printf("标称 %s / 偏慢5%% %s / 偏快5%% %s\n",
           ok1 ? "合格" : "不合格", ok2 ? "合格" : "不合格", ok3 ? "合格" : "不合格");

    return (ok1 && ok2 && ok3) ? 0 : 1;
}
