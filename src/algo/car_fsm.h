/*
 * car_fsm.h —— 整车状态机：待机 -> 循迹 -> 终点刹车 -> 停稳
 *
 * 纯逻辑，零寄存器访问。hal 层每 CTRL_PERIOD_MS 调一次 car_step()，
 * 把读到的探头掩码喂进来，拿输出去驱动电机。
 *
 * 状态流转：
 *
 *   上电 ──> [CAR_IDLE]  驱动失能（TB6612 STBY=0），电机不转，等按键
 *              │ car_start()（按键发车）
 *              ▼
 *          [CAR_RUN]    循迹；用 111 判据数十字；第 2 次十字后累计里程
 *              │ 里程 >= DIST_CROSS2_TO_FINISH_MM - BRAKE_LEAD_MM
 *              │ 或丢线超时（安全）
 *              ▼
 *          [CAR_BRAKE]  刹车，保持 BRAKE_HOLD_TICKS 个周期
 *              ▼
 *          [CAR_DONE]   停稳，驱动失能
 *
 * 【十字计数为什么用"边沿 + 冷却"而不是"连续 N 拍确认"】
 *   横线宽 18mm。车速 0.9 m/s 时车压过横线只有 18/900 = 20ms = 2 个控制周期，
 *   "连续 3 拍才算一次"会漏计。所以改成：从不处于 CROSS 变为 CROSS 的那一刻计一次，
 *   然后进入冷却期（COOLDOWN_TICKS），冷却期内不再计数。
 *   冷却 20 拍 = 200ms，车走约 140mm，远大于 18mm 横线，不会重复计。
 */
#ifndef CAR_FSM_H
#define CAR_FSM_H

#include "line_sensor.h"
#include "pid.h"
#include "motor_mix.h"
#include "odometer.h"

typedef enum {
    CAR_IDLE = 0,
    CAR_RUN,
    CAR_BRAKE,
    CAR_DONE
} car_state_t;

typedef struct {
    int left_pwm;       /* -100..100 */
    int right_pwm;
    int drive_enable;  /* 1=使能驱动，0=失能（STBY 拉低） */
    int brake;          /* 1=刹车（hal 层决定用短接制动还是滑行） */
    car_state_t state;
    int cross_count;    /* 已确认的十字次数 */
    float dist_mm;      /* 累计里程 */
} car_out_t;

typedef struct {
    car_state_t state;

    pid_t pid;
    motor_slew_t slew;
    odometer_t odo;

    int cross_count;        /* 已确认的十字次数 */
    int cross_ticks;        /* 连续处于 CROSS 的拍数（防抖用） */
    int in_cross;           /* 上一拍是否处于 CROSS（用于边沿检测） */
    int cross_cooldown;     /* 冷却剩余拍数 */
    float last_cross_dist;  /* 上一次确认十字时的里程（间距合理性检查） */

    float dist_since_cross2;/* 第 2 次十字之后累计的里程 */
    int cross2_seen;        /* 是否已经过第 2 次十字 */

    /*
     * 第 1 次十字之后累计的里程（第二级停车用）。
     * ⚠️ 必须用累计值而不是 (odo.dist_mm - last_cross_dist)：
     *    last_cross_dist 是在本拍里程累加【之前】记录的，
     *    两者差一拍（约 5.4mm），会让第二级比第一级系统性偏 5.4mm。
     *    用累计值和第一级完全对称。
     */
    float dist_since_cross1;

    float last_error;       /* 上一拍偏差（丢线时按它继续搜索） */
    int lost_ticks;         /* 连续丢线拍数 */

    int brake_ticks;        /* 刹车已持续拍数 */
} car_t;

/* ---- 可调参数（来自 config.h，由 car_fsm.c 在 car_init 里装进去） ---- */
typedef struct {
    float kp, ki, kd;
    float pid_out_max;
    float pid_integral_max;

    int speed_straight;     /* 直道基础占空比 */
    int speed_curve;        /* 弯道基础占空比 */
    float curve_err_th;     /* |error| 超过它就用弯道速度 */
    int pwm_max;
    int slew_ramp;

    int cross_confirm_ticks;    /* 连续多少拍处于 CROSS 才认定（防毛刺） */
    int cross_cooldown_ticks;
    float cross_min_gap_mm;     /* 两次十字的最小里程间距（太近说明同一处被数两次） */
    /*
     * 终点定位方式：
     *   1 = 用「第 2 次十字」当基准（3 路探头才有 111 判据）
     *   0 = 用整圈里程（2 路探头识别不了十字，只能这样）
     * 整圈里程的误差是按比例放大的，4906mm 比 2444mm 差一倍。
     */
    int use_cross_anchor;
    float dist_cross2_to_finish_mm; /* 第 2 次 111 检测点 -> 车头冲线点 */
    float dist_total_lap_mm;        /* 无十字定位时：整圈里程 */
    float stop_offset_mm;           /* 目标停车点：冲线后多少 mm */
    float overshoot_limit_mm;       /* 里程兜底：超过一圈这么多还没停就强制刹车 */
    float brake_dist_mm;            /* 从开始刹车到停稳的距离（上车实测，仿真里由惯性决定） */
    int brake_hold_ticks;
    int lost_stop_ticks;

    /* ---- 第二级停车：漏检第 2 次十字时用第 1 次十字定位（2026-12-17 新增）---- */
    float dist_cross1_to_finish_mm; /* 第 1 次 111 检测点 -> 车头冲线点 = 1488 + 2444 */
    float stop_offset_backup_mm;    /* 第二级的停车偏移（可用窗口比第一级窄） */
    float cross1_dist_min_mm;       /* 第 1 次十字里程低于它视为误识别，不启用第二级 */
    float cross1_dist_max_mm;       /* 第 1 次十字里程高于它视为误识别，不启用第二级 */

    float mm_s_at_full;     /* 占空比 100% 的线速度 */
} car_cfg_t;

void car_default_cfg(car_cfg_t *cfg);
void car_init(car_t *c, const car_cfg_t *cfg);
/* 按键发车：只有 IDLE 状态才会响应 */
void car_start(car_t *c, const car_cfg_t *cfg);
void car_step(car_t *c, const car_cfg_t *cfg, sensor_mask_t mask, float dt, car_out_t *out);

#endif /* CAR_FSM_H */
