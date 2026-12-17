/*
 * main.c —— 完整固件（2026-12-17）
 *
 * 【调度结构】
 *   定时器 0 每 100us 中断：
 *     - pwm_tick()              推进软件 PWM
 *     - 每 CTRL_TICKS 次置 g_ctrl_flag（= 10ms）
 *   主循环看到 g_ctrl_flag 就跑一拍：
 *     按键 -> 读探头 -> car_step -> motor_apply -> LED 显示
 *
 * 【上电行为】规则要求"上电静止，按键后才启动"：
 *   motor_init() 在 timer0_init() 之前执行，先把 STBY 拉低、PWM 清零；
 *   car_init() 让状态停在 CAR_IDLE。
 *   所以从上电到按键之前，电机不可能转。
 *   只有 gpio_key_pressed() 触发 car_start() 才进入 CAR_RUN。
 *
 * 【实验板验证的预期现象】
 *   探头引脚悬空时，P3 是准双向口、内部上拉 -> 读到高电平
 *   -> 按 SENSOR_ACTIVE_LEVEL=0（低电平压线）换算成全 0 -> 判丢线。
 *
 *   上电          LED 高 4 位 = 0（IDLE）   电机不转
 *   按 K3         LED 高 4 位 = 1（RUN）
 *   约 0.5 s 后   LED 高 4 位 = 2（BRAKE）-> 3（DONE）  丢线保护停车
 *
 * 【这一步验证不了什么】
 *   循迹、十字计数、终点停车 —— 都需要真实探头输入，
 *   等杜邦线 + TCRT5000 到货再测（docs/14 痛点 P2）。
 */
#include "config.h"
#include "hal/timer.h"
#include "hal/pwm.h"
#include "hal/motor.h"
#include "hal/gpio.h"
#include "hal/pinout.h"
#include "algo/car_fsm.h"

/*
 * ⚠️ 三个结构体合计超过 128 字节，SMALL 模型下放不进 DATA 区
 *    （会报 C249 'DATA': SEGMENT TOO LARGE）。必须声明为 xdata。
 */
static car_t     xdata g_car;
static car_cfg_t xdata g_cfg;
static car_out_t xdata g_out;

void main(void)
{
    sensor_mask_t mask;
#if BOARD == BOARD_DEMO
    unsigned char led;       /* 只在实验板用（LED 显示），车用板型下不声明 */
#endif

    /*
     * ---- 初始化：顺序有讲究 ----
     * motor_init() 必须在 timer0_init() 之前 ——
     * 先把 STBY 拉低、PWM 清零，再开中断，
     * 这样从"上电"到"中断开始跑"之间电机都不可能动。
     */
    gpio_init();
    motor_init();
    pwm_init();
    timer0_init();

    car_default_cfg(&g_cfg);
    car_init(&g_car, &g_cfg);

#if BOARD == BOARD_DEMO
    P2 = 0xFF;              /* 共阳 LED，高电平灭 -> 全灭 */
#endif

    while (1) {
        if (!g_ctrl_flag) {
            continue;       /* 等 10ms 标志，不空转 */
        }
        g_ctrl_flag = 0;

        /* 按键发车：car_start() 内部只在 CAR_IDLE 时生效，按住不放也不会重复发车 */
        if (gpio_key_pressed()) {
            car_start(&g_car, &g_cfg);
        }

        mask = gpio_read_sensors();
        car_step(&g_car, &g_cfg, mask, 0.01f, &g_out);
        motor_apply(g_out.left_pwm, g_out.right_pwm, g_out.brake, g_out.drive_enable);

#if BOARD == BOARD_DEMO
        /*
         * 高 4 位 = 状态（IDLE0/RUN1/BRAKE2/DONE3），低 4 位 = 十字计数。
         * 实验板 LED 是共阳（低电平亮），所以取反让"亮 = 1"符合直觉。
         * 主控板没有板载 LED，这段被条件编译掉，不占程序空间。
         */
        led = (unsigned char)(((unsigned char)g_out.state << 4) |
                              (unsigned char)(g_out.cross_count & 0x0F));
        P2 = (unsigned char)(~led);
#endif
    }
}
