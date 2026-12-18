/*
 * sim_lap.c —— 整圈仿真 + 发车偏差扫描 + 异常注入（PC 上跑，不进固件）
 *
 * 2026-12-16 重写。上一版有两个严重问题（Codex 复核发现）：
 *   1. 把"进入 CAR_DONE"当成跑完 —— 丢线停车也判合格。
 *      2 路+慢5% 那组实际只走了 2822mm（一圈 4906mm）就丢了线，仍被判"合格"。
 *   2. 无论结果如何都 return 0 —— 测试脚本永远显示 ALL TESTS PASSED。
 *
 * 现在：
 *   - 判定区分 7 种结局，正常完赛才算通过
 *   - 退出码反映结果，失败时 run_tests.ps1 会报错
 *   - 加发车偏差扫描（横向 ±8mm × 角度 ±2.86° × 速度 ±5% = 45 组/配置）
 *   - 加异常注入（直道误读 101/111、漏检第二次十字）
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
#define DEG2RAD         (3.14159265f / 180.0f)

/* ---- 结局分类：只有 LAP_OK 才算通过 ---- */
typedef enum {
    LAP_OK = 0,
    LAP_TIMEOUT,        /* 跑满 30 秒还没停 */
    LAP_LOST_STOP,      /* 丢线超时导致的安全停车 */
    LAP_OFF_TRACK,      /* 车身完全离线 */
    LAP_SHORT_DIST,     /* 里程明显不足（没跑完一圈） */
    LAP_BAD_STOP_POS,   /* 停车位置不在 0~500mm */
    LAP_CROSS_COUNT     /* 十字计数不对 */
} lap_status_t;

static const char *status_name(lap_status_t s)
{
    switch (s) {
    case LAP_OK:           return "OK";
    case LAP_TIMEOUT:      return "超时";
    case LAP_LOST_STOP:    return "丢线停车";
    case LAP_OFF_TRACK:    return "离线";
    case LAP_SHORT_DIST:   return "里程不足";
    case LAP_BAD_STOP_POS: return "停车越界";
    case LAP_CROSS_COUNT:  return "十字计数错";
    default:               return "?";
    }
}

typedef struct {
    const char *name;
    int   sensor_count;
    float sensor_spacing;
    float mm_s_at_full;
    int   speed_straight;   /* 直道占空比 */
    int   speed_curve;      /* 弯道占空比 */
} sim_cfg_t;

static sim_cfg_t CONFIGS[] = {
    { "3路 40/40", 3, 13.0f, 900.0f, 40, 40 },
    { "3路 50/40", 3, 13.0f, 900.0f, 50, 40 },
    { "3路 55/40", 3, 13.0f, 900.0f, 55, 40 },
    { "3路 60/40", 3, 13.0f, 900.0f, 60, 40 },
    { "3路 65/40", 3, 13.0f, 900.0f, 65, 40 }
};
#define N_CFG ((int)(sizeof(CONFIGS) / sizeof(CONFIGS[0])))

/* ---- 异常注入类型 ---- */
typedef enum {
    INJ_NONE = 0,
    INJ_GLITCH_101,     /* 直道误读一次 101，仅 1 拍 */
    INJ_GLITCH_111,     /* 直道误读一次 111，仅 1 拍 */
    INJ_MISS_CROSS2     /* 漏掉第二次十字 */
} inject_t;

typedef struct {
    lap_status_t status;
    float time_s;
    float real_dist_mm;
    int   off_ticks;
    float max_err_mm;
    int   cross_count;
    float past_p_mm;
    /*
     * 原始读数里 111 的最长连续拍数（注入之前统计）。
     * 【用途】验证几何推导 —— 探头排横向排列，过横线时沿行驶方向只有线宽 18mm：
     *   360 mm/s -> 18/360 = 50 ms ≈ 5 拍
     *   540 mm/s -> 18/540 = 33 ms ≈ 3.3 拍
     *   900 mm/s -> 18/900 = 20 ms ≈ 2 拍
     * 若实测明显大于这些值，说明推导错了（2026-12-17 我在这上面错了两次，
     * 所以改成让仿真输出实测值，而不是靠手算）。
     */
    int   max_cross_run;
    /*
     * 可信定位的个数（0/1/2）。
     * ⚠️ 2026-12-18 批 3 之后 cross_count 是【原始事件数】（含假事件），
     *    不能用来判"十字识别是否正确"—— 要用这个。
     */
    int   anchors_found;
    /*
     * 停车位置的另外两个判据（2026-12-17 加严）。
     * 【为什么需要】只查 past_p_mm（x 坐标差）不够：车头如果拐到别处去了，
     * 只要 x 碰巧落在 P 之后 0~500mm 就会被判"合格"，但它其实已经跑出赛道。
     */
    float nose_off_y_mm;    /* 车头偏离 P~Q 直道中心线多少 mm */
    float heading_cos;      /* 车头朝向的 cos，>0 表示朝 +x（冲线方向） */
} lap_result_t;

/*
 * 跑一圈。
 *   lateral_mm  发车横向偏移（mm，正 = 偏向 +y）
 *   angle_deg   发车车头角度偏差（度）
 *   speed_scale 实际速度 / 标定速度
 *   inject      异常注入类型
 */
static void run_lap(const sim_cfg_t *sc, float lateral_mm, float angle_deg,
                    float speed_scale, inject_t inject, lap_result_t *r)
{
    vehicle_t veh;
    car_t car;
    car_cfg_t cfg;
    car_out_t out;
    sensor_mask_t mask;
    int tick;
    float err;
    float nose_x;
    float nose_y;
    int glitch_done;
    int miss_done;
    int miss_ticks;
    int run111;             /* 当前连续 111 的拍数（诊断用） */

    track_init();
    line_sensor_set_count(sc->sensor_count);

    vehicle_init(&veh, TRACK_P_X - NOSE_AHEAD_MM, TRACK_P_Y + lateral_mm,
                 angle_deg * DEG2RAD,
                 WHEELBASE_MM, sc->mm_s_at_full,
                 SENSOR_AHEAD_MM, sc->sensor_spacing);
    veh.sensor_count = sc->sensor_count;
    veh.speed_scale = speed_scale;

    car_default_cfg(&cfg);
    cfg.speed_straight = sc->speed_straight;
    cfg.speed_curve = sc->speed_curve;
    cfg.use_cross_anchor = (sc->sensor_count == 3) ? 1 : 0;
    cfg.lost_stop_ticks = 50;      /* 显式固定，不受 config.h 的调试值影响 */
    car_init(&car, &cfg);
    car_start(&car, &cfg);

    r->off_ticks = 0;
    r->max_err_mm = 0.0f;
    r->max_cross_run = 0;
    glitch_done = 0;
    miss_done = 0;
    miss_ticks = 0;
    run111 = 0;

    for (tick = 0; tick < MAX_TICKS; tick++) {
        mask = vehicle_read_sensors(&veh);

        /*
         * 统计【原始读数】的 111 连续拍数 —— 必须放在注入之前，
         * 否则注入会人为改掉 mask，统计到的就不是真实几何了。
         */
        if (mask == 0x07) {
            run111++;
            if (run111 > r->max_cross_run) {
                r->max_cross_run = run111;
            }
        } else {
            run111 = 0;
        }

        /* ---- 异常注入 ---- */
        if (inject == INJ_GLITCH_101 && !glitch_done && tick == 300) {
            mask = 0x05;                 /* 直道中段误读一次 101 */
            glitch_done = 1;
        } else if (inject == INJ_GLITCH_111 && !glitch_done && tick == 300) {
            mask = 0x07;                 /* 直道中段误读一次 111 */
            glitch_done = 1;
        } else if (inject == INJ_MISS_CROSS2 && miss_ticks > 0) {
            /*
             * 持续屏蔽整个通过过程。
             * ⚠️ 第一版用 veh.x < 1300 判断"离开十字"，但探头前伸 60mm，
             * 车中心到 1300 时探头还在横线上，结果还是被数到了。
             * 改成固定屏蔽 100 拍（1 秒，远超通过十字所需的 30ms）。
             */
            if (mask == 0x07) {
                mask = 0x02;
            }
            miss_ticks--;
        } else if (inject == INJ_MISS_CROSS2 && miss_ticks == 0 &&
                   !miss_done && car.cross_count == 1 && mask == 0x07 &&
                   (car.odo.dist_mm - car.last_cross_dist) >= cfg.cross_min_gap_mm) {
            /*
             * 2026-12-17 修正（Codex 复核发现，我独立复现）：
             *
             * 旧条件只判 cross_count == 1，而 111 会持续好几拍
             * （18mm / 车速：360mm/s 时约 5 拍），cross_count 在第 2 拍就变成 1 ——
             * 于是注入在【第一次十字的尾部】就触发，屏蔽掉的是第一次，
             * 第二次照常计数。
             *
             * 结果就是测试报告里那句自相矛盾的 "漏检第 2 十字: OK 十字 2"：
             * 既然漏检了，为什么还数到两次？因为根本没漏检。
             *
             * 加上"距上次十字 >= cross_min_gap_mm"后，只有状态机真正会
             * 接受为第 2 次的那次 111 才会被屏蔽。
             *
             * ⚠️ 这里原先的注释写的是"111 持续约 12 拍（18+26=44mm）"，
             *    几何推导是【错的】：探头排横向排列，26mm 是横向尺寸，
             *    沿行驶方向只有线宽 18mm。结论（注入打在尾部）碰巧对，
             *    但依据是假的。实际拍数由 max_cross_run 诊断输出。
             */
            miss_ticks = 40;       /* 400ms，远超 111 的实际拍数 */
            miss_done = 1;
            mask = 0x02;
        }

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
            break;
        }
    }

    r->time_s = (float)(tick + 1) * DT;
    r->real_dist_mm = veh.real_dist_mm;
    r->cross_count = out.cross_count;
    r->anchors_found = (car.cross1_anchor >= 0.0f ? 1 : 0) +
                       (car.cross2_anchor >= 0.0f ? 1 : 0);
    nose_x = veh.x + NOSE_AHEAD_MM * (float)cos((double)veh.theta);
    nose_y = veh.y + NOSE_AHEAD_MM * (float)sin((double)veh.theta);
    r->past_p_mm = nose_x - TRACK_P_X;
    r->nose_off_y_mm = (float)fabs((double)(nose_y - TRACK_P_Y));
    r->heading_cos = (float)cos((double)veh.theta);

    /* ---- 判定：只有正常完赛才 OK ---- */
    r->status = LAP_OK;
    if (tick >= MAX_TICKS) {
        r->status = LAP_TIMEOUT;
    } else if (r->off_ticks > 0) {
        r->status = LAP_OFF_TRACK;
    } else if (car.lost_ticks >= cfg.lost_stop_ticks) {
        r->status = LAP_LOST_STOP;       /* 丢线超时导致的停车 */
    } else if (r->real_dist_mm < 0.9f * track_total_length()) {
        r->status = LAP_SHORT_DIST;      /* 没跑完一圈 */
    } else {
        /*
         * 十字计数的预期值：正常完赛必须正好 2 次。
         * 注入"漏检第 2 次十字"时预期是 1 次 —— 这同时也是注入是否生效的标志。
         *
         * ⚠️ 十字计数和停车位置必须是【两个独立 if】，不能写成 else if 链：
         *    写成链的话，进了十字计数的分支就再也不会查停车位置，
         *    "计数对但停错地方"会被漏判。
         */
        if (sc->sensor_count == 3) {
            int expect_cross;
            expect_cross = (inject == INJ_MISS_CROSS2) ? 1 : 2;
            /* 用 anchors_found 而不是 cross_count：后者含假事件 */
            if (r->anchors_found != expect_cross) {
                r->status = LAP_CROSS_COUNT;
            }
        }
        if (r->status == LAP_OK &&
            (r->past_p_mm < 0.0f || r->past_p_mm > STOP_LIMIT_MM)) {
            r->status = LAP_BAD_STOP_POS;
        }
        /*
         * ⚠️ 2026-12-17 加严：光查 x 坐标差不够。
         *
         * 车头如果拐到别处去了，只要 x 碰巧落在 P 之后 0~500mm 就会被判合格，
         * 但它其实已经跑出赛道。所以必须同时确认：
         *   - 车头还在 P~Q 直道附近（|y - P_y| <= 40mm）
         *   - 车头朝向冲线方向（cos(theta) > 0）
         *
         * Codex 的独立判据用的就是这个组合（16 个顺序检查点 + zone 判定），
         * 他指出我的 past_p_mm 单判据会放过"车已经拐走"的情况。
         */
        if (r->status == LAP_OK && r->nose_off_y_mm > 40.0f) {
            r->status = LAP_BAD_STOP_POS;
        }
        if (r->status == LAP_OK && r->heading_cos <= 0.0f) {
            r->status = LAP_BAD_STOP_POS;
        }
    }
}

/* ---- 发车偏差扫描 ---- */
static int scan_offsets(const sim_cfg_t *sc, int verbose, inject_t inject)
{
    static const float LATS[5] = { -8.0f, -4.0f, 0.0f, 4.0f, 8.0f };
    static const float ANGS[3] = { -2.86f, 0.0f, 2.86f };
    static const float SCALES[3] = { 0.95f, 1.00f, 1.05f };
    lap_result_t r;
    int li, ai, si;
    int total, pass;
    int fail_hist[7];
    int k;

    for (k = 0; k < 7; k++) {
        fail_hist[k] = 0;
    }
    total = 0;
    pass = 0;

    for (li = 0; li < 5; li++) {
        for (ai = 0; ai < 3; ai++) {
            for (si = 0; si < 3; si++) {
                run_lap(sc, LATS[li], ANGS[ai], SCALES[si], inject, &r);
                total++;
                if (r.status == LAP_OK) {
                    pass++;
                } else {
                    fail_hist[(int)r.status]++;
                    if (verbose) {
                        printf("    失败: 横%+.0fmm 角%+.2f° 速%.2f -> %s"
                               " (里程%.0f 十字%d 过P%+.0f)\n",
                               LATS[li], ANGS[ai], SCALES[si],
                               status_name(r.status), r.real_dist_mm,
                               r.cross_count, r.past_p_mm);
                    }
                }
            }
        }
    }

    printf("  %-12s 发车偏差扫描 %2d/%2d 通过", sc->name, pass, total);
    if (pass < total) {
        printf("  失败分布:");
        for (k = 1; k < 7; k++) {
            if (fail_hist[k] > 0) {
                printf(" %s×%d", status_name((lap_status_t)k), fail_hist[k]);
            }
        }
    }
    printf("\n");
    return (pass == total) ? 1 : 0;
}

/* ---- 异常注入测试 ---- */
static int test_injection(const sim_cfg_t *sc)
{
    lap_result_t r;
    int all_ok;

    all_ok = 1;

    run_lap(sc, 0.0f, 0.0f, 1.00f, INJ_GLITCH_101, &r);
    printf("    误读一次 101 : %-12s (用时 %.2fs 十字 %d 过P %+.0f)\n",
           status_name(r.status), r.time_s, r.cross_count, r.past_p_mm);
    if (r.status != LAP_OK) all_ok = 0;

    run_lap(sc, 0.0f, 0.0f, 1.00f, INJ_GLITCH_111, &r);
    printf("    误读一次 111 : %-12s (用时 %.2fs 十字 %d 过P %+.0f)\n",
           status_name(r.status), r.time_s, r.cross_count, r.past_p_mm);
    if (r.status != LAP_OK) all_ok = 0;

    run_lap(sc, 0.0f, 0.0f, 1.00f, INJ_MISS_CROSS2, &r);
    printf("    漏检第 2 十字: %-12s (用时 %.2fs 十字 %d 过P %+.0f)\n",
           status_name(r.status), r.time_s, r.cross_count, r.past_p_mm);
    /*
     * 2026-12-17 修正：这一项现在【计入判定】，分两层验收。
     *
     * 第 1 层 —— 注入确实生效：cross_count 必须 == 1。
     *   旧版本既不检查这个、又把这整项排除在判定外，于是
     *   "漏检第 2 十字: OK 十字 2" 这种自相矛盾的结果也能显示通过。
     *   这一层是 A 阶段（修注入）的验收标准。
     *
     * 第 2 层 —— 停车位置合格：status == LAP_OK。
     *   这一层由 B 阶段（三级停车）保证。A 阶段【故意不加】，
     *   否则 A 一做完测试就红，两个阶段的验收标准混在一起。
     *   B 做完后回来补这个检查。
     */
    if (r.cross_count != 1) {
        printf("      !! 注入失效：cross_count 应为 1，实际 %d\n", r.cross_count);
        all_ok = 0;
    }
    /*
     * 第 2 层：停车位置合格。2026-12-17 三级停车做完后补上。
     * 在这之前（只有一级停车 + 整圈 800mm 兜底），这一项过P +753mm 是不合格的。
     */
    if (r.status != LAP_OK) {
        printf("      !! 停车位置不合格：%s（过P %+.0fmm）\n",
               status_name(r.status), r.past_p_mm);
        all_ok = 0;
    }

    return all_ok;
}

int main(void)
{
    lap_result_t r;
    int ci;
    int main_ok;
    int inj_ok;
    int cfg_ok;

    printf("==== 整圈仿真（发车偏差 + 异常注入）====\n");
    track_init();
    printf("赛道 %d 段，总长 %.0f mm；控制周期 %d ms，轮距 %.0f mm\n",
           track_seg_count(), track_total_length(), CTRL_PERIOD_MS, WHEELBASE_MM);
    printf("发车偏差：横向 ±8mm × 角度 ±2.86° × 速度 ±5%% = 45 组/配置\n\n");

    /* ---- 基准：标称条件 ---- */
    printf("【基准】标称条件（无偏差、无注入）\n");
    main_ok = 1;
    for (ci = 0; ci < N_CFG; ci++) {
        run_lap(&CONFIGS[ci], 0.0f, 0.0f, 1.00f, INJ_NONE, &r);
        printf("  %-12s %-12s 用时 %5.2fs 十字 %d 偏离 %5.1fmm 过P %+5.0fmm 111最长 %d 拍\n",
               CONFIGS[ci].name, status_name(r.status), r.time_s,
               r.cross_count, r.max_err_mm, r.past_p_mm, r.max_cross_run);
        if (r.status != LAP_OK) main_ok = 0;
    }

    /*
     * ---- 111 持续拍数：用仿真实测验证几何推导 ----
     *
     * 推导：探头排横向排列（垂直于行驶方向），三个探头在同一纵向位置，
     * 横线也是横向的 -> 车只需走完【线宽】，沿行驶方向没有探头排宽。
     *   理论拍数 = 线宽 / 车速 / 控制周期
     *
     * ⚠️ 2026-12-17 我在这上面错了两次（先写对 18mm，后"自我纠正"成 44mm，
     *    Codex 指出 26mm 是横向尺寸）。所以不再靠手算，直接让仿真报数，
     *    实测明显偏离理论值就说明推导有问题。
     */
    printf("\n【111 持续拍数】验证「沿行驶方向只有线宽 %.0f mm」的推导\n",
           2.0f * TRACK_HALF_WIDTH_MM);
    printf("  %-12s %8s %14s %8s\n", "配置", "车速", "理论", "实测");
    for (ci = 0; ci < N_CFG; ci++) {
        float v_mm_s;
        float theory_ms;
        int theory_ticks;

        run_lap(&CONFIGS[ci], 0.0f, 0.0f, 1.00f, INJ_NONE, &r);

        v_mm_s = CONFIGS[ci].mm_s_at_full * (float)CONFIGS[ci].speed_straight / 100.0f;
        theory_ms = 2.0f * TRACK_HALF_WIDTH_MM / v_mm_s * 1000.0f;
        theory_ticks = (int)(theory_ms / (float)CTRL_PERIOD_MS + 0.5f);

        printf("  %-12s %5.0f mm/s %5.1f ms=%2d拍 %4d 拍%s\n",
               CONFIGS[ci].name, v_mm_s, theory_ms, theory_ticks, r.max_cross_run,
               (r.max_cross_run <= theory_ticks + 1) ? "" : "  <-- 偏大，推导存疑");
    }

    /*
     * ---- 判据余量：验证加严的停车判据真的在起作用 ----
     *
     * 2026-12-17 加了两个判据（车头偏离直道 <= 40mm、朝向 cos > 0）。
     * 加严后全部用例仍然通过 —— 但这可能只是"车本来就停在直道上"，
     * 新判据没机会起作用。这里打印实际值，看离阈值还有多远：
     *   - 若实测值远小于 40mm，说明正常停车确实很正，判据是"防未来"
     *   - 若实测值贴近 40mm，说明判据在边缘，需要重新审视
     */
    printf("\n【判据余量】停车时车头偏离 P~Q 直道中心线（阈值 40mm）\n");
    printf("  %-12s %12s %12s %10s\n", "配置", "偏离直道", "朝向cos", "判定");
    for (ci = 0; ci < N_CFG; ci++) {
        run_lap(&CONFIGS[ci], 0.0f, 0.0f, 1.00f, INJ_NONE, &r);
        printf("  %-12s %9.1f mm %10.3f %10s\n",
               CONFIGS[ci].name, r.nose_off_y_mm, r.heading_cos,
               (r.nose_off_y_mm <= 40.0f && r.heading_cos > 0.0f) ? "合格" : "不合格");
    }

    /* ---- 发车偏差扫描 ---- */
    printf("\n【发车偏差扫描】\n");
    cfg_ok = 1;
    for (ci = 0; ci < N_CFG; ci++) {
        if (!scan_offsets(&CONFIGS[ci], 0, INJ_NONE)) {
            cfg_ok = 0;
        }
    }

    /* ---- 异常注入 ---- */
    printf("\n【异常注入】（用 3 路 40/40）\n");
    inj_ok = test_injection(&CONFIGS[0]);

    /* ---- 成绩预估 ---- */
    printf("\n【成绩预估】实际用时 + 探头罚时\n");
    for (ci = 0; ci < N_CFG; ci++) {
        float penalty;
        penalty = 2.0f * (float)CONFIGS[ci].sensor_count;
        run_lap(&CONFIGS[ci], 0.0f, 0.0f, 1.00f, INJ_NONE, &r);
        printf("  %-12s %.2fs + %.0fs = %.2fs  (%s)\n",
               CONFIGS[ci].name, r.time_s, penalty, r.time_s + penalty,
               status_name(r.status));
    }

    printf("\n==== 汇总 ====\n");
    printf("基准（标称条件）  : %s\n", main_ok ? "全部合格" : "有不合格");
    printf("发车偏差扫描      : %s\n", cfg_ok ? "全部合格" : "有不合格（65/40 已被证伪，属预期发现）");
    printf("异常注入          : %s\n", inj_ok ? "全部通过" : "有失败");

    /*
     * 退出码只反映【主方案】是否可靠：
     *   - 基准（标称条件）必须全过
     *   - 异常注入必须全过
     *   - 发车偏差扫描只要求默认配置（60/40，即 CONFIGS[3]）通过
     *     65/40 失败是有意的对比结论，不该让测试脚本报错
     *   - 漏检 cross2 的发车偏差扫描必须全过（三级停车的验收，2026-12-17 加）
     */
    {
        int default_ok;
        int miss_ok;

        default_ok = scan_offsets(&CONFIGS[3], 0, INJ_NONE);
        printf("默认配置 60/40    : %s\n", default_ok ? "发车偏差扫描通过" : "发车偏差扫描失败");

        /*
         * 漏检第 2 次十字的发车偏差扫描 —— 三级停车的验收。
         * Codex 复验：整圈+800mm 兜底只有 14/45 停进规定区；
         * 改用第 1 次十字定位（+1488+2444+225mm）后 45/45。
         */
        printf("\n【漏检第 2 次十字 · 发车偏差扫描】（三级停车验收）\n");
        miss_ok = scan_offsets(&CONFIGS[3], 0, INJ_MISS_CROSS2);
        printf("漏检 cross2 兜底  : %s\n", miss_ok ? "全部停入规定区" : "有组未停入规定区");

        return (main_ok && inj_ok && default_ok && miss_ok) ? 0 : 1;
    }
}
