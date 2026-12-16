/*
 * car_fsm.c —— 整车状态机
 * 纯逻辑，零寄存器访问。
 */
#include "car_fsm.h"
#include "config.h"

void car_default_cfg(car_cfg_t *cfg)
{
    cfg->kp = PID_KP;
    cfg->ki = PID_KI;
    cfg->kd = PID_KD;
    cfg->pid_out_max = PID_OUT_MAX;
    cfg->pid_integral_max = PID_INTEGRAL_MAX;

    cfg->speed_straight = SPEED_BASE_STRAIGHT;
    cfg->speed_curve = SPEED_BASE_CURVE;
    cfg->curve_err_th = 0.4f;
    cfg->pwm_max = MOTOR_PWM_MAX;
    cfg->slew_ramp = SPEED_RAMP_PER_TICK;

    cfg->cross_confirm_ticks = CROSS_CONFIRM_TICKS;
    cfg->cross_cooldown_ticks = 20;                    /* 200ms 冷却 */
    cfg->cross_min_gap_mm = CROSS_MIN_GAP_MM;
    cfg->use_cross_anchor = 1;                         /* 默认用第 2 次十字定位 */
    cfg->dist_cross2_to_finish_mm = DIST_CROSS2_TO_FINISH_MM;
    cfg->dist_total_lap_mm = TRACK_LENGTH_MM;
    cfg->stop_offset_mm = STOP_OFFSET_MM;
    cfg->overshoot_limit_mm = OVERSHOOT_LIMIT_MM;
    cfg->brake_dist_mm = BRAKE_DIST_MM;
    cfg->brake_hold_ticks = 30;                        /* 刹车保持 300ms */
    cfg->lost_stop_ticks = 50;                         /* 丢线 500ms 就安全停车 */

    cfg->mm_s_at_full = SPEED_MM_S_AT_FULL;
}

static void car_reset_run_vars(car_t *c, const car_cfg_t *cfg)
{
    pid_reset(&c->pid);
    motor_slew_init(&c->slew, cfg->slew_ramp);
    odometer_reset(&c->odo);

    c->cross_count = 0;
    c->cross_ticks = 0;
    c->in_cross = 0;
    c->cross_cooldown = 0;
    c->last_cross_dist = 0.0f;
    c->dist_since_cross2 = 0.0f;
    c->cross2_seen = 0;
    c->last_error = 0.0f;
    c->lost_ticks = 0;
    c->brake_ticks = 0;
}

void car_init(car_t *c, const car_cfg_t *cfg)
{
    pid_init(&c->pid, cfg->kp, cfg->ki, cfg->kd,
             -cfg->pid_out_max, cfg->pid_out_max, cfg->pid_integral_max);
    motor_slew_init(&c->slew, cfg->slew_ramp);
    odometer_reset(&c->odo);

    c->state = CAR_IDLE;
    c->cross_count = 0;
    c->cross_ticks = 0;
    c->in_cross = 0;
    c->cross_cooldown = 0;
    c->last_cross_dist = 0.0f;
    c->dist_since_cross2 = 0.0f;
    c->cross2_seen = 0;
    c->last_error = 0.0f;
    c->lost_ticks = 0;
    c->brake_ticks = 0;
}

void car_start(car_t *c, const car_cfg_t *cfg)
{
    if (c->state != CAR_IDLE) {
        return;                      /* 只有待机时按键才有效 */
    }
    car_reset_run_vars(c, cfg);
    c->state = CAR_RUN;
}

void car_step(car_t *c, const car_cfg_t *cfg, sensor_mask_t mask, float dt, car_out_t *out)
{
    line_state_t st;
    float error;
    float diff;
    int base;
    motor_cmd_t target;
    motor_cmd_t cmd;
    int avg;

    /* 默认输出：不动、不使能、不刹车 */
    out->left_pwm = 0;
    out->right_pwm = 0;
    out->drive_enable = 0;
    out->brake = 0;
    out->state = c->state;
    out->cross_count = c->cross_count;
    out->dist_mm = c->odo.dist_mm;

    if (c->state == CAR_IDLE || c->state == CAR_DONE) {
        return;                      /* 驱动保持失能，电机不转 */
    }

    if (c->state == CAR_BRAKE) {
        out->brake = 1;
        out->drive_enable = 1;       /* 短接制动需要驱动使能 */
        c->brake_ticks++;
        if (c->brake_ticks >= cfg->brake_hold_ticks) {
            c->state = CAR_DONE;
            out->state = CAR_DONE;
        }
        return;
    }

    /* ================= CAR_RUN ================= */
    st = line_classify(mask);

    /*
     * ---- 十字：连续 N 拍确认 + 冷却 + 里程间距检查 ----
     *
     * 三重保护（2026-12-16 Codex 异常注入实测后加的）：
     *   1. 连续 CROSS_CONFIRM_TICKS 拍才认定 —— 原来"边沿触发"时，
     *      直道误读一次 10ms 毛刺就会多计一次十字，车提前 3.8 秒停在错误路段
     *   2. 冷却 200ms —— 同一处横线不会被数两次
     *   3. 里程间距 > CROSS_MIN_GAP_MM —— 间距太近说明是误识别
     *
     * CROSS_CONFIRM_TICKS 取 2 而不是 3：
     *   车速 0.9 m/s 时压过 18mm 横线只有 20ms = 2 拍，取 3 会漏检；
     *   车速 0.63 m/s 时有 2.86 拍，取 2 仍能可靠识别。
     */
    if (c->cross_cooldown > 0) {
        c->cross_cooldown--;
    }
    if (st == LINE_CROSS) {
        if (c->cross_ticks < 255) {
            c->cross_ticks++;
        }
        if (c->cross_ticks >= cfg->cross_confirm_ticks && !c->in_cross) {
            int ok;

            ok = 1;
            if (c->cross_cooldown > 0) {
                ok = 0;
            }
            if (c->cross_count > 0 &&
                (c->odo.dist_mm - c->last_cross_dist) < cfg->cross_min_gap_mm) {
                ok = 0;               /* 间距太近：同一处被数两次 */
            }
            if (ok) {
                c->cross_count++;
                c->last_cross_dist = c->odo.dist_mm;
                c->cross_cooldown = cfg->cross_cooldown_ticks;
                if (c->cross_count == 2) {
                    c->cross2_seen = 1;
                    c->dist_since_cross2 = 0.0f;
                }
            }
            c->in_cross = 1;
        }
    } else {
        c->cross_ticks = 0;
        c->in_cross = 0;
    }

    /* ---- 偏差 ---- */
    if (st == LINE_LOST) {
        error = c->last_error;       /* 丢线：按上一拍方向继续搜索 */
        c->lost_ticks++;
    } else if (st == LINE_CROSS) {
        error = 0.0f;                /* 十字直穿，不转向 */
        c->lost_ticks = 0;
    } else {
        error = (float)line_error_q(mask) / (float)LINE_ERR_FULL;
        c->last_error = error;       /* 只记"真实偏差"，十字/丢线不覆盖它 */
        c->lost_ticks = 0;
    }

    /* ---- 弯道降速 ---- */
    if (error > cfg->curve_err_th || error < -cfg->curve_err_th) {
        base = cfg->speed_curve;
    } else {
        base = cfg->speed_straight;
    }

    /* ---- PID -> 差速 -> 软启动 ---- */
    diff = pid_step(&c->pid, error, dt);
    motor_mix(base, (int)diff, cfg->pwm_max, &target);
    motor_slew_step(&c->slew, &target, &cmd);

    out->left_pwm = cmd.left;
    out->right_pwm = cmd.right;
    out->drive_enable = 1;

    /*
     * ---- 里程 ----
     * ⚠️ 必须用【带符号平均】(left + right) / 2，不能用 (|left| + |right|) / 2。
     * 内轮反转时（比如 left=-30, right=90），实际线速度是 (-30+90)/2 = 30%，
     * 用绝对值会算成 (30+90)/2 = 60%，里程直接高估一倍。
     * 2026-12-14 多配置仿真时，80mm 轮差速大把这个 bug 暴露出来了。
     */
    avg = (cmd.left + cmd.right) / 2;
    odometer_step(&c->odo, avg, cfg->mm_s_at_full, dt);
    out->dist_mm = c->odo.dist_mm;

    /*
     * ---- 终点：走到"冲线点 + 目标偏移 - 刹车距离"就刹车 ----
     * 绝不能早停：车头没过 P 就停 = 计时没结束，一直计到超时。
     *
     * 定位基准两种：
     *   有十字判据（3 路）-> 从第 2 次十字算起，里程短、误差小
     *   无十字判据（2 路）-> 从发车算整圈里程，误差按比例放大一倍
     */
    if (cfg->use_cross_anchor) {
        if (c->cross2_seen) {
            c->dist_since_cross2 += c->odo.speed_mm_s * dt;
            if (c->dist_since_cross2 >=
                    cfg->dist_cross2_to_finish_mm + cfg->stop_offset_mm - cfg->brake_dist_mm) {
                c->state = CAR_BRAKE;
                c->brake_ticks = 0;
            }
        }
    } else {
        if (c->odo.dist_mm >=
                cfg->dist_total_lap_mm + cfg->stop_offset_mm - cfg->brake_dist_mm) {
            c->state = CAR_BRAKE;
            c->brake_ticks = 0;
        }
    }

    /*
     * ---- 兜底：里程明显超过一圈还没停 ----
     * 触发场景：漏检第 2 次十字（Codex 异常注入实测会让车越过终点一直跑，
     * 最后靠丢线才停）。有了这道兜底，最坏情况是停车位置不对（罚 5s），
     * 而不是跑到没电或超时。
     */
    if (c->state == CAR_RUN &&
        c->odo.dist_mm >= cfg->dist_total_lap_mm + cfg->overshoot_limit_mm) {
        c->state = CAR_BRAKE;
        c->brake_ticks = 0;
    }

    /* ---- 丢线超时：安全停车 ---- */
    if (c->state == CAR_RUN && c->lost_ticks >= cfg->lost_stop_ticks) {
        c->state = CAR_BRAKE;
        c->brake_ticks = 0;
    }

    if (c->state == CAR_BRAKE) {
        out->state = CAR_BRAKE;
        out->brake = 1;
        out->left_pwm = 0;
        out->right_pwm = 0;
    }

    /*
     * ⚠️ out->cross_count 必须在函数【结尾】再同步一次。
     * 开头那次赋值反映的是"这一拍开始时"的计数，会比实际滞后一拍——
     * 2026-12-16 写防抖测试时发现的：十字恰好在这一拍被确认，
     * 调用方读到的却还是旧值。
     */
    out->cross_count = c->cross_count;
    out->dist_mm = c->odo.dist_mm;
}
