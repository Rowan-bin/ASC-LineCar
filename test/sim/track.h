/*
 * track.h —— 参考赛道的几何模型（仅用于 PC 仿真，不进固件）
 *
 * 按 docs/06-参考赛道.md 的坐标建模：14 段，直线 + 圆弧。
 * 坐标系与文档一致：左上角原点，x 向右，y 向下，单位 mm。
 *
 * 【注意 y 轴向下带来的"左右转"含义】
 *   车头方向角 theta = atan2(dy, dx)。
 *   左转（车头往画面上方转）-> theta 减小；右转 -> theta 增大。
 *   圆弧用"角度从 a0 变到 a1"描述：a1 < a0 是左转，a1 > a0 是右转。
 */
#ifndef TRACK_H
#define TRACK_H

#define TRACK_SEG_LINE 0
#define TRACK_SEG_ARC  1

typedef struct {
    int type;
    /* 直线段 */
    float x0, y0, x1, y1;
    /* 圆弧段 */
    float cx, cy, r, a0, a1;
    float len;
} track_seg_t;

void track_init(void);
int  track_seg_count(void);
const track_seg_t *track_seg(int i);

/* 点 (x,y) 到赛道中心线的最小距离（mm） */
float track_dist_to_line(float x, float y);

/* 该点是否压在黑线上（距离 < 线宽/2） */
int track_is_on_line(float x, float y);

/* 赛道中心线总长（mm） */
float track_total_length(void);

/* 起点 P、十字中心 X、停车上限 Q 的坐标 */
#define TRACK_P_X  600.0f
#define TRACK_P_Y  860.0f
#define TRACK_Q_X  1100.0f
#define TRACK_Q_Y  860.0f
#define TRACK_X_X  1360.0f
#define TRACK_X_Y  500.0f

/* 线宽 18mm（得力电工胶布），压线判定用半宽 */
#define TRACK_LINE_WIDTH_MM   18.0f
#define TRACK_HALF_WIDTH_MM   (TRACK_LINE_WIDTH_MM / 2.0f)

#endif /* TRACK_H */
