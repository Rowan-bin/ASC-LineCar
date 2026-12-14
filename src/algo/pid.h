/*
 * pid.h —— 位置式 PID（带条件积分抗饱和）
 *
 * 纯逻辑，零寄存器访问，PC 可测。
 *
 * 借鉴开源项目 stm32-chesscar-lib 的提醒：
 *   "条件积分抗饱和，不止积分限幅" —— 输出已经饱和且误差还在同号时，
 *   继续积分只会让积分项越涨越难拉回来，所以这时候【不积分】。
 */
#ifndef PID_H
#define PID_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
    float integral_max;

    float integral;      /* 积分累积 */
    float prev_error;    /* 上一拍误差 */
    unsigned char primed; /* 0 = 还没喂过任何一拍 */
} pid_t;

void pid_init(pid_t *p, float kp, float ki, float kd,
              float out_min, float out_max, float integral_max);

/* 清空积分与上一拍误差（发车 / 重新起步时调用） */
void pid_reset(pid_t *p);

/*
 * 走一拍。
 *   error  本拍误差（负=需左转，正=需右转；调用方用 line_error_q()/1000.0）
 *   dt     本拍时长（秒），本项目 = CTRL_PERIOD_MS / 1000
 * 返回已限幅的控制量（差速量，占空比 %）。
 */
float pid_step(pid_t *p, float error, float dt);

#endif /* PID_H */
