/*
 * config.h —— 全车参数唯一入口
 *
 * 借鉴开源项目 stm32-chesscar-lib 的做法：机械/电气/场地参数集中在一处，
 * 调参不用翻代码。改这里就行，别散着改各模块。
 *
 * 编码约定：C89 风格（Keil C51 与 gcc -std=gnu89 都能编）
 * 长度单位 mm，时间单位 ms，速度单位 mm/s，占空比 0~100（%）
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ================= 赛道（参考赛道，docs/06-参考赛道.md） ================= */
#define TRACK_LINE_WIDTH_MM        18.0    /* 得力电工胶布宽 */
#define TRACK_LENGTH_MM            4906.0  /* 一圈总长 */
#define DIST_P_TO_CROSS1_MM        1043.0  /* 起点 P -> 第 1 次过十字 */
#define DIST_CROSS1_TO_CROSS2_MM   1488.0  /* 第 1 次 -> 第 2 次过十字 */
/*
 * 第 2 次十字【检测点】 -> 车头冲线点 P 的路径距离。
 * 不是 2375！2375 是"十字中心 -> P"，而 111 出现在探头排进入横线的那一刻，
 * 比"车头到达十字中心"早 【探头前伸 + 半线宽】 = 60 + 9 = 69mm。
 *   2375 + 69 = 2444mm
 * 2026-12-14 整圈仿真实测：按 2375 算会早停 123mm。
 */
#define DIST_CROSS2_TO_FINISH_MM   2444.0
#define STOP_LIMIT_MM              500.0   /* 冲线后必须在 500mm 内停 */

/* ================= 探头 ================= */
#define SENSOR_COUNT               3
#define SENSOR_SPACING_MM          13.0    /* 相邻探头间距，12~15mm，必须小于线宽 18mm */
#define SENSOR_AHEAD_MM            60.0    /* 探头排在车头前方多远 */
#define SENSOR_ACTIVE_LEVEL        0       /* 压线时的电平：0=低电平压线（多数模块） */

/* 十字防抖：111 连续出现多少个控制周期才算一次十字 */
#define CROSS_CONFIRM_TICKS        3

/* ================= 车辆 ================= */
#define WHEEL_DIAMETER_MM          65.0
#define WHEELBASE_MM               130.0   /* 两驱动轮间距 */
#define GEAR_RATIO                 48.0    /* TT130 减速比 */

/* ================= 控制时序 ================= */
#define CTRL_PERIOD_MS             10      /* 控制周期 */
#define PWM_PERIOD_TICKS           100     /* PWM 计数 0~99 -> 100Hz */
#define MOTOR_PWM_MAX              100     /* 占空比上限（%） */

/* ================= 速度策略 ================= */
#define SPEED_BASE_STRAIGHT        65      /* 直道基础占空比（%） */
#define SPEED_BASE_CURVE           40      /* 弯道基础占空比（%） */
#define SPEED_MIN                  20      /* 最低占空比，低于此电机可能转不动 */
#define SPEED_RAMP_PER_TICK        2       /* 软启动：每周期占空比最多涨多少 */

/* ================= PID（输出 = 差速量，单位：占空比 %） ================= */
/*
 * 调参记录（2026-12-14，整圈仿真）：
 *   KP=18/KD=6 时车过不了 R180 的 A 弯——3 路探头偏差只有 5 档
 *   （0 / ±0.5 / ±1.0），error 顶到 1.0 也只输出 18，而 R180 在 405mm/s 下
 *   需要差速约 32%。提高到 40/8 后再看仿真结果。
 */
#define PID_KP                     40.0
#define PID_KI                     0.0     /* 先不用积分，循迹一般 PD 足够 */
#define PID_KD                     8.0
#define PID_OUT_MAX                60      /* 差速上限 */
#define PID_OUT_MIN                (-60)
#define PID_INTEGRAL_MAX           30      /* 积分限幅 */

/* ================= 终点停车 ================= */
/*
 * 目标停车点 = 冲线点之后 STOP_OFFSET_MM。
 *
 * 【为什么不是"刚过线就停"】无编码器时里程是按占空比线性估的，实际速度会偏离标定值。
 * 仿真推算（2026-12-14）：设速度偏差 ±5%，D = 2444mm，则要求
 *     129mm <= STOP_OFFSET_MM <= 360mm
 * 取 250mm，两边各留余量。偏差超过 ±5% 就无解——这是无编码器的硬约束。
 *
 * 【关键】宁可晚停（冲线后 500mm 内）也绝不能早停：早停 = 计时没结束。
 * 有编码器时里程误差 <1%，这个值可以放宽到 150~450mm。
 */
#define STOP_OFFSET_MM             250.0   /* 目标：冲线后 250mm 停车（含刹车距离） */
#define BRAKE_DIST_MM              0.0     /* 从开始刹车到停稳的距离，上车实测后填；仿真里由惯性模型决定 */

/* ================= 里程估算（无编码器时用） ================= */
#define SPEED_MM_S_AT_FULL         900.0   /* 占空比 100% 时的线速度（mm/s），上车标定 */
#define SPEED_MM_S_AT_ZERO         0.0

#endif /* CONFIG_H */
