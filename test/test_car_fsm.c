/*
 * test_car_fsm.c —— 整车状态机自测
 *
 * 用假传感器数据把整圈流程走一遍：
 * 待机 -> 发车 -> 循迹 -> 数十字 -> 第 2 次十字后跑里程 -> 刹车 -> 停稳
 */
#include <stdio.h>
#include "car_fsm.h"

static int g_pass = 0;
static int g_fail = 0;

#define DT (0.01f)

static void check(int cond, const char *name, long got, long want)
{
    if (cond) {
        g_pass++;
        printf("  PASS  %-44s (got %ld)\n", name, got);
    } else {
        g_fail++;
        printf("  FAIL  %-44s got %ld, want %ld\n", name, got, want);
    }
}

/* 连喂 n 拍同一个掩码 */
static void feed(car_t *c, const car_cfg_t *cfg, sensor_mask_t m, int n, car_out_t *out)
{
    int i;
    for (i = 0; i < n; i++) {
        car_step(c, cfg, m, DT, out);
    }
}

static void test_idle(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;

    printf("[待机]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);

    car_step(&c, &cfg, 0x02, DT, &out);
    check(out.state == CAR_IDLE, "上电后是 IDLE", out.state, CAR_IDLE);
    check(out.drive_enable == 0, "IDLE 时驱动失能", out.drive_enable, 0);
    check(out.left_pwm == 0 && out.right_pwm == 0, "IDLE 时电机不转", out.left_pwm, 0);

    /* 未发车时喂 111 不该计十字 */
    feed(&c, &cfg, 0x07, 10, &out);
    check(out.cross_count == 0, "IDLE 时不计十字", out.cross_count, 0);
}

static void test_run_direction(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;

    printf("[循迹方向]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);
    car_start(&c, &cfg);
    check(c.state == CAR_RUN, "发车后进入 RUN", c.state, CAR_RUN);

    /* 居中：稳定后左右应相等 */
    feed(&c, &cfg, 0x02, 60, &out);
    check(out.left_pwm == out.right_pwm, "居中 010 -> 左右相等", out.left_pwm, out.right_pwm);
    check(out.drive_enable == 1, "RUN 时驱动使能", out.drive_enable, 1);

    /* 左+中压线 = 车偏右 = 需要左转 = 左轮慢右轮快 */
    feed(&c, &cfg, 0x03, 60, &out);
    check(out.left_pwm < out.right_pwm, "110 -> 需左转 -> 左轮慢", out.left_pwm, out.right_pwm);

    /* 中+右压线 = 车偏左 = 需要右转 = 左轮快右轮慢 */
    feed(&c, &cfg, 0x06, 60, &out);
    check(out.left_pwm > out.right_pwm, "011 -> 需右转 -> 左轮快", out.left_pwm, out.right_pwm);

    /* 弯道降速：严重偏移时基础速度应低于直道 */
    feed(&c, &cfg, 0x02, 60, &out);
    {
        int straight_left;
        int curve_left;
        straight_left = out.left_pwm;
        feed(&c, &cfg, 0x01, 60, &out);
        curve_left = out.left_pwm;
        check(curve_left < straight_left, "严重偏移时速度低于直道", curve_left, straight_left);
    }
}

static void test_cross_count(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;

    printf("[十字计数：边沿 + 冷却]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);
    car_start(&c, &cfg);

    feed(&c, &cfg, 0x02, 60, &out);      /* 先跑一会儿 */
    check(out.cross_count == 0, "没遇到横线时计数为 0", out.cross_count, 0);

    /* 连续 5 拍 111 只算 1 次（边沿触发，不是每拍都计） */
    feed(&c, &cfg, 0x07, 5, &out);
    check(out.cross_count == 1, "连续 5 拍 111 只计 1 次", out.cross_count, 1);

    /* 冷却期内再来一次不该计数 */
    feed(&c, &cfg, 0x02, 5, &out);
    feed(&c, &cfg, 0x07, 3, &out);
    check(out.cross_count == 1, "冷却期内不重复计", out.cross_count, 1);

    /*
     * 冷却期过后（20 拍）再遇横线 -> 第 2 次。
     * ⚠️ 两次十字之间必须走够 CROSS_MIN_GAP_MM（300mm），否则会被里程检查判为
     *    "同一处被数两次"而拒绝。60% 占空比约 5.4mm/拍 -> 喂 60 拍 ≈ 324mm。
     *    （2026-12-16 加了里程合理性检查后，原来的 25 拍不够，测试一度失败。）
     */
    feed(&c, &cfg, 0x02, 60, &out);
    feed(&c, &cfg, 0x07, 3, &out);
    check(out.cross_count == 2, "冷却后第 2 次横线 -> 计数 2", out.cross_count, 2);

    /*
     * 防抖验证单独放在 test_debounce()（干净的 car 实例），
     * 因为在 test_cross_count 里测会被前面累计的里程/冷却状态污染。
     */
}

static void test_finish(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;
    int i;
    int saw_brake;

    printf("[终点：第 2 次十字 + 2.37m]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);
    car_start(&c, &cfg);

    feed(&c, &cfg, 0x02, 60, &out);
    feed(&c, &cfg, 0x07, 3, &out);      /* 第 1 次十字 */
    feed(&c, &cfg, 0x02, 60, &out);     /* 走够 300mm 里程间距 */
    feed(&c, &cfg, 0x07, 3, &out);      /* 第 2 次十字 */
    check(out.cross_count == 2, "已过第 2 次十字", out.cross_count, 2);

    /* 第 2 次十字后一直居中跑，应该在 2.37m 减去提前量处刹车 */
    saw_brake = 0;
    for (i = 0; i < 800; i++) {
        car_step(&c, &cfg, 0x02, DT, &out);
        if (out.state == CAR_BRAKE || out.state == CAR_DONE) {
            saw_brake = 1;
            break;
        }
    }
    check(saw_brake == 1, "跑够里程后触发刹车", out.state, CAR_BRAKE);
    check(out.brake == 1, "刹车标志置位", out.brake, 1);
    check(out.left_pwm == 0 && out.right_pwm == 0, "刹车时电机停转", out.left_pwm, 0);

    /*
     * 真正要验的是"第 2 次十字之后走了多远才刹车"——这直接决定终点停车精度。
     * 阈值 = 检测点到冲线点 + 目标偏移 - 刹车距离。
     * （累计里程 out.dist_mm 没有参考价值：测试里第 2 次十字是人为喂的，位置不真实。）
     */
    printf("       第 2 次十字后累计 %.0f mm，阈值 %.0f mm\n",
           c.dist_since_cross2,
           cfg.dist_cross2_to_finish_mm + cfg.stop_offset_mm - cfg.brake_dist_mm);
    check(c.dist_since_cross2 >= cfg.dist_cross2_to_finish_mm + cfg.stop_offset_mm - cfg.brake_dist_mm,
          "刹车时已走满阈值里程", (long)c.dist_since_cross2, 2694);
    check(c.dist_since_cross2 <
              cfg.dist_cross2_to_finish_mm + cfg.stop_offset_mm - cfg.brake_dist_mm + 20.0f,
          "刹车时没有走过头（一步 6.3mm 内）", (long)c.dist_since_cross2, 2694);

    /* 刹车保持后进入 DONE，并保持失能 */
    feed(&c, &cfg, 0x02, 60, &out);
    check(out.state == CAR_DONE, "刹车保持后进入 DONE", out.state, CAR_DONE);
    check(out.drive_enable == 0, "DONE 后驱动失能", out.drive_enable, 0);

    /* 记录刹车那一刻的里程，供人工核对 */
    printf("       刹车时累计里程 %.0f mm（参考：一圈 4906 mm）\n", out.dist_mm);
}

static void test_lost_line(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;

    printf("[丢线处理]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);
    car_start(&c, &cfg);

    /* 先往左偏一点，让 last_error 定下来 */
    feed(&c, &cfg, 0x03, 60, &out);
    check(out.left_pwm < out.right_pwm, "丢线前：需左转", out.left_pwm, out.right_pwm);

    /* 丢线后短时间应沿用上一拍方向继续搜索 */
    feed(&c, &cfg, 0x00, 10, &out);
    check(out.state == CAR_RUN, "丢线 100ms 内仍在循迹", out.state, CAR_RUN);
    check(out.left_pwm < out.right_pwm, "丢线时沿用上一拍方向", out.left_pwm, out.right_pwm);

    /* 丢线超时 -> 安全停车 */
    feed(&c, &cfg, 0x00, 60, &out);
    check(out.state == CAR_BRAKE || out.state == CAR_DONE, "丢线 500ms 后安全停车", out.state, CAR_BRAKE);
}

/*
 * 十字防抖：单拍毛刺不计数，连续 CROSS_CONFIRM_TICKS 拍才认定。
 * （2026-12-16 加的——原来"边沿触发"时，单拍 10ms 毛刺就会误计数，
 *   Codex 异常注入实测会让车提前 3.8 秒停在错误路段。）
 * 用干净的 car 实例，避免被前面测试累计的里程/冷却状态污染。
 */
static void test_debounce(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;

    printf("[十字防抖]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);
    car_start(&c, &cfg);

    feed(&c, &cfg, 0x02, 60, &out);     /* 先跑起来，过了软启动阶段 */

    feed(&c, &cfg, 0x07, 1, &out);      /* 只喂 1 拍：不够确认 */
    check(out.cross_count == 0, "单拍毛刺不计数", out.cross_count, 0);

    feed(&c, &cfg, 0x07, 1, &out);      /* 凑够连续 2 拍 */
    check(out.cross_count == 1, "连续 2 拍才认定", out.cross_count, 1);

    /* 101 不算十字（Codex 实测：101 当十字会误识别） */
    feed(&c, &cfg, 0x02, 100, &out);
    feed(&c, &cfg, 0x05, 3, &out);
    check(out.cross_count == 1, "101 不算十字", out.cross_count, 1);
}

/*
 * 里程兜底：漏检第 2 次十字时车会一直跑（Codex 异常注入实测）。
 * 兜底保证最坏情况是"停车位置不对罚 5s"，而不是跑到没电或超时。
 */
static void test_overshoot_fallback(void)
{
    car_t c;
    car_cfg_t cfg;
    car_out_t out;
    int i;
    int saw_brake;

    printf("[里程兜底]\n");
    car_default_cfg(&cfg);
    car_init(&c, &cfg);
    car_start(&c, &cfg);

    /* 让"第 2 次十字"条件永远不触发，模拟漏检 */
    cfg.dist_cross2_to_finish_mm = 1.0e9f;
    cfg.use_cross_anchor = 1;

    saw_brake = 0;
    for (i = 0; i < 3000; i++) {
        car_step(&c, &cfg, 0x02, DT, &out);
        if (out.state == CAR_BRAKE || out.state == CAR_DONE) {
            saw_brake = 1;
            break;
        }
    }
    check(saw_brake == 1, "漏检十字时里程兜底强制停车", out.state, CAR_BRAKE);
    check(out.cross_count == 0, "全程没遇到十字（喂的是 010）", out.cross_count, 0);
    printf("       兜底触发时里程 %.0f mm（一圈 %.0f + 兜底 %.0f）\n",
           out.dist_mm, cfg.dist_total_lap_mm, cfg.overshoot_limit_mm);
}

int main(void)
{
    printf("==== car_fsm 自测 ====\n");
    test_idle();
    test_run_direction();
    test_cross_count();
    test_debounce();
    test_finish();
    test_lost_line();
    test_overshoot_fallback();
    printf("---- %d passed, %d failed ----\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
