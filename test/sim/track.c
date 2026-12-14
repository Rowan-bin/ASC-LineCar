/*
 * track.c —— 参考赛道几何（PC 仿真用）
 */
#include <math.h>
#include "track.h"

#define PI 3.14159265358979f
#define TWO_PI (2.0f * PI)
#define MAX_SEGS 20

static track_seg_t g_segs[MAX_SEGS];
static int g_nseg = 0;

static void add_line(float x0, float y0, float x1, float y1)
{
    track_seg_t *s;
    float dx, dy;

    if (g_nseg >= MAX_SEGS) return;
    s = &g_segs[g_nseg++];
    s->type = TRACK_SEG_LINE;
    s->x0 = x0; s->y0 = y0;
    s->x1 = x1; s->y1 = y1;
    dx = x1 - x0; dy = y1 - y0;
    s->len = (float)sqrt((double)(dx * dx + dy * dy));
}

/* turn_left=1 表示左转（角度 a1 < a0） */
static void add_arc(float cx, float cy, float r,
                    float ex0, float ey0, float ex1, float ey1, int turn_left)
{
    track_seg_t *s;
    float span;

    if (g_nseg >= MAX_SEGS) return;
    s = &g_segs[g_nseg++];
    s->type = TRACK_SEG_ARC;
    s->cx = cx; s->cy = cy; s->r = r;
    s->a0 = (float)atan2((double)(ey0 - cy), (double)(ex0 - cx));
    s->a1 = (float)atan2((double)(ey1 - cy), (double)(ex1 - cx));

    /* 把角度差规整到 (-2pi, 2pi)，方向由 turn_left 决定 */
    if (turn_left) {
        while (s->a1 > s->a0) s->a1 -= TWO_PI;
        while (s->a0 - s->a1 > TWO_PI) s->a1 += TWO_PI;
    } else {
        while (s->a1 < s->a0) s->a1 += TWO_PI;
        while (s->a1 - s->a0 > TWO_PI) s->a1 -= TWO_PI;
    }
    span = s->a1 - s->a0;
    if (span < 0) span = -span;
    s->len = r * span;
}

void track_init(void)
{
    g_nseg = 0;

    /* 按放样顺序：P -> A -> B -> C -> D -> E -> F -> G -> 回到 P */
    add_line(600.0f, 860.0f, 1180.0f, 860.0f);                    /* P -> A入口 */
    add_arc(1180.0f, 680.0f, 180.0f,                              /* A 左转90 */
            1180.0f, 860.0f, 1360.0f, 680.0f, 1);
    add_line(1360.0f, 680.0f, 1360.0f, 320.0f);                    /* 竖线，过十字中心 */
    add_arc(1540.0f, 320.0f, 180.0f,                              /* B 右转90 */
            1360.0f, 320.0f, 1540.0f, 140.0f, 0);
    add_line(1540.0f, 140.0f, 1680.0f, 140.0f);
    add_arc(1680.0f, 320.0f, 180.0f,                              /* C 右转180 半圆 */
            1680.0f, 140.0f, 1680.0f, 500.0f, 0);
    add_line(1680.0f, 500.0f, 1100.0f, 500.0f);                    /* 横线，过十字中心 */
    add_arc(1100.0f, 250.0f, 250.0f,                              /* D 右转73.74 */
            1100.0f, 500.0f, 860.0f, 320.0f, 0);
    add_arc(620.0f, 390.0f, 250.0f,                               /* E 左转73.74 */
            860.0f, 320.0f, 620.0f, 140.0f, 1);
    add_line(620.0f, 140.0f, 360.0f, 140.0f);
    add_arc(360.0f, 360.0f, 220.0f,                               /* F 左转90 */
            360.0f, 140.0f, 140.0f, 360.0f, 1);
    add_line(140.0f, 360.0f, 140.0f, 640.0f);
    add_arc(360.0f, 640.0f, 220.0f,                               /* G 左转90 */
            140.0f, 640.0f, 360.0f, 860.0f, 1);
    add_line(360.0f, 860.0f, 600.0f, 860.0f);                     /* 回到 P */
}

int track_seg_count(void)
{
    return g_nseg;
}

const track_seg_t *track_seg(int i)
{
    if (i < 0 || i >= g_nseg) return 0;
    return &g_segs[i];
}

float track_total_length(void)
{
    int i;
    float sum;
    sum = 0.0f;
    for (i = 0; i < g_nseg; i++) {
        sum += g_segs[i].len;
    }
    return sum;
}

/* 角度是否落在 a0 -> a1 这段弧上 */
static int angle_in_arc(float ang, float a0, float a1)
{
    float span;
    float rel;

    span = a1 - a0;
    if (span >= 0.0f) {
        rel = (float)fmod((double)(ang - a0), (double)TWO_PI);
        if (rel < 0.0f) rel += TWO_PI;
        return (rel <= span) ? 1 : 0;
    } else {
        rel = (float)fmod((double)(a0 - ang), (double)TWO_PI);
        if (rel < 0.0f) rel += TWO_PI;
        return (rel <= -span) ? 1 : 0;
    }
}

static float dist_point(float x0, float y0, float x1, float y1)
{
    float dx, dy;
    dx = x1 - x0; dy = y1 - y0;
    return (float)sqrt((double)(dx * dx + dy * dy));
}

static float seg_dist(const track_seg_t *s, float x, float y)
{
    float dx, dy, t, px, py;
    float d, ang, d0, d1;

    if (s->type == TRACK_SEG_LINE) {
        dx = s->x1 - s->x0;
        dy = s->y1 - s->y0;
        t = ((x - s->x0) * dx + (y - s->y0) * dy) / (dx * dx + dy * dy);
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        px = s->x0 + t * dx;
        py = s->y0 + t * dy;
        return dist_point(x, y, px, py);
    }

    dx = x - s->cx;
    dy = y - s->cy;
    d = (float)sqrt((double)(dx * dx + dy * dy));
    ang = (float)atan2((double)dy, (double)dx);
    if (angle_in_arc(ang, s->a0, s->a1)) {
        return (d > s->r) ? (d - s->r) : (s->r - d);
    }

    d0 = dist_point(x, y,
                    s->cx + s->r * (float)cos((double)s->a0),
                    s->cy + s->r * (float)sin((double)s->a0));
    d1 = dist_point(x, y,
                    s->cx + s->r * (float)cos((double)s->a1),
                    s->cy + s->r * (float)sin((double)s->a1));
    return (d0 < d1) ? d0 : d1;
}

float track_dist_to_line(float x, float y)
{
    int i;
    float best, d;

    best = 1.0e9f;
    for (i = 0; i < g_nseg; i++) {
        d = seg_dist(&g_segs[i], x, y);
        if (d < best) best = d;
    }
    return best;
}

int track_is_on_line(float x, float y)
{
    return (track_dist_to_line(x, y) < TRACK_HALF_WIDTH_MM) ? 1 : 0;
}
