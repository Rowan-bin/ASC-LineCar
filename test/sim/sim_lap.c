/*
 * sim_lap.c —— 整圈仿真 + 多配置对比（PC 上跑，不进固件）
 *
 * 把 algo 层（car_fsm + line_sensor + pid + motor_mix + odometer）和
 * 赛道几何、车辆运动学接起来，模拟跑完参考赛道一圈。
 *
 * 对比四组配置，回答"物料能不能换"：
 *   3 路 + 65mm 轮（当前基准）  2 路 + 65mm 轮
 *   3 路 + 80mm 轮              2 路 + 80mm 轮
 * 每组再跑 标称 / 偏慢 5% / 偏快 5% 三个速度场景。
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
#define OFF_TRACK_MM    (CAR_HALF_W_MM + TRACK_HALF_WIDTH_MM)

typedef struct {
    const char *name;
    int   sensor_count;
    float sensor_spacing;
    float mm_s_at_full;
    float brake_dist_mm;
} sim_cfg_t;

/*
 * 2 路间距必须【小于线宽 18mm】：两探头对称跨在线两侧，线居中时两路都压线。
 *   间距 14mm -> 探头在 ±7mm，偏离 ±2mm 内两路都压（居中），±16mm 外才丢线。
 *   （第一版用 18mm，探头正好落在 ±9mm = 线半宽上，判定 < 9 为假 -> 两路都判不压线，
 *     车一启动就"丢线"，仿真 0.8 秒就停了。那组数据是假的，已修正。）
 */
static sim_cfg_t CONFIGS[] = {
    { "3路+65mm轮", 3, 13.0f, 900.0f,                        0.0f },
    { "2路+65mm轮", 2, 14.0f, 900.0f,                        0.0f },
    { "3路+80mm轮", 3, 13.0f, 900.0f * 80.0f / 65.0f,        0.0f },
    { "2路+80mm轮", 2, 14.0f, 900.0f * 80.0f / 65.0f,        0.0f }
};
#define N_CFG ((int)(sizeof(CONFIGS) / sizeof(CONFIGS[0])))

typedef struct {
    float time_s;
    float real_dist_mm;
    float est_dist_mm;
    int   off_ticks;
    float max_err_mm;
    int   cross_count;
    float past_p_mm;
    int   finished;
} lap_result_t;

static void run_lap(const sim_cfg_t *sc, float speed_scale, lap_result_t *r)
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
    line_sensor_set_count(sc->sensor_count);

    vehicle_init(&veh, TRACK_P_X - NOSE_AHEAD_MM, TRACK_P_Y, 0.0f,
                 WHEELBASE_MM, sc->mm_s_at_full,
                 SENSOR_AHEAD_MM, sc->sensor_spacing);
    veh.sensor_count = sc->sensor_count;
    veh.speed_scale = speed_scale;

    car_default_cfg(&cfg);
    cfg.brake_dist_mm = sc->brake_dist_mm;
    /* 2 路没有"全黑 = 横线"判据，识别不了十字 -> 只能靠整圈里程停车 */
    cfg.use_cross_anchor = (sc->sensor_count == 3) ? 1 : 0;
    car_init(&car, &cfg);
    car_start(&car, &cfg);

    r->off_ticks = 0;
    r->max_err_mm = 0.0f;
    r->finished = 0;

    for (tick = 0; tick < MAX_TICKS; tick++) {
        mask = vehicle_read_sensors(&veh);
        car_step(&car, &cfg, mask, DT, &out);
        vehicle_step(&veh, out.left_pwm, out.right_pwm, out.brake, DT);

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
    nose_x = veh.x + NOSE_AHEAD_MM * (float)cos((double)veh.theta);
    r->past_p_mm = nose_x - TRACK_P_X;
}

static int judge(const sim_cfg_t *sc, const lap_result_t *r)
{
    if (!r->finished) return 0;
    if (r->off_ticks > 0) return 0;
    if (sc->sensor_count == 3 && r->cross_count != 2) return 0;
    if (r->past_p_mm < 0.0f) return 0;                  /* 早停 = 计时没结束 */
    if (r->past_p_mm > STOP_LIMIT_MM) return 0;         /* 冲出 500mm */
    return 1;
}

int main(void)
{
    lap_result_t r;
    int ci, si;
    int all_ok;
    static const float SCALES[3] = { 1.00f, 0.95f, 1.05f };
    static const char *SNAMES[3] = { "标称", "慢5%", "快5%" };

    printf("==== 整圈仿真 · 多配置对比 ====\n");
    track_init();
    printf("赛道 %d 段，总长 %.0f mm；控制周期 %d ms，轮距 %.0f mm\n\n",
           track_seg_count(), track_total_length(), CTRL_PERIOD_MS, WHEELBASE_MM);

    printf("%-12s %-6s %7s %6s %5s %8s %9s %6s\n",
           "配置", "速度", "用时s", "离线", "十字", "最大偏离", "过P(mm)", "判定");
    printf("--------------------------------------------------------------------------------\n");

    all_ok = 1;
    for (ci = 0; ci < N_CFG; ci++) {
        for (si = 0; si < 3; si++) {
            int ok;
            run_lap(&CONFIGS[ci], SCALES[si], &r);
            ok = judge(&CONFIGS[ci], &r);
            if (!ok) all_ok = 0;

            printf("%-12s %-6s %7.2f %6d %5d %7.1fmm %+9.0f %6s\n",
                   CONFIGS[ci].name, SNAMES[si], r.time_s, r.off_ticks,
                   r.cross_count, r.max_err_mm, r.past_p_mm,
                   ok ? "合格" : "不合格");
        }
        printf("--------------------------------------------------------------------------------\n");
    }

    /* 罚时对比：探头个数 x 2s */
    printf("\n成绩预估（实际用时 + 探头罚时）：\n");
    for (ci = 0; ci < N_CFG; ci++) {
        float penalty;
        penalty = 2.0f * (float)CONFIGS[ci].sensor_count;
        run_lap(&CONFIGS[ci], 1.00f, &r);
        printf("  %-12s 实际 %.2fs + 探头 %.0fs = %.2fs\n",
               CONFIGS[ci].name, r.time_s, penalty, r.time_s + penalty);
    }

    printf("\n汇总：%s\n", all_ok ? "全部合格" : "有不合格项（见上表）");
    return 0;
}
