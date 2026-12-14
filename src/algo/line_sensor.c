/*
 * line_sensor.c —— 3 路红外探头判定与加权偏差
 * 纯逻辑，零寄存器访问。
 */
#include "line_sensor.h"

/* 加权偏差：左=-1000（需左转），中=0，右=+1000（需右转） */
#define W_LEFT   (-LINE_ERR_FULL)
#define W_MID    (0)
#define W_RIGHT  (LINE_ERR_FULL)

/* 探头数量：默认 3 路 */
static int g_sensor_count = 3;

void line_sensor_set_count(int n)
{
    g_sensor_count = (n == 2) ? 2 : 3;
}

int line_sensor_get_count(void)
{
    return g_sensor_count;
}

sensor_mask_t sensor_mask_from_raw(unsigned char raw, unsigned char active_level)
{
    unsigned char m;
    unsigned char valid;

    valid = (g_sensor_count == 2) ? 0x03 : SENSOR_ALL;
    m = (unsigned char)(raw & valid);
    if (active_level == 0) {
        m = (unsigned char)(~m);          /* 低电平压线 -> 取反 */
    }
    return (sensor_mask_t)(m & valid);
}

line_state_t line_classify(sensor_mask_t mask)
{
    if (g_sensor_count == 2) {
        /*
         * 2 路（bit0=左 bit1=右）：没有"全黑 = 横线"这个判据，
         * 所以【识别不了十字】——这是 2 路方案最大的代价。
         */
        switch (mask & 0x03) {
        case 0x00: return LINE_LOST;
        case 0x03: return LINE_CENTER;      /* 两路都压线 = 线在中间 */
        case 0x01: return LINE_HARD_LEFT;   /* 只有左压线 = 车偏右 = 需左转 */
        case 0x02: return LINE_HARD_RIGHT;
        default:   return LINE_LOST;
        }
    }

    switch (mask & SENSOR_ALL) {
    case 0x07: return LINE_CROSS;       /* 111 全黑：横线 */
    case 0x00: return LINE_LOST;        /* 000 全白：丢线 */
    case 0x01: return LINE_HARD_LEFT;   /* 100 只有左 */
    case 0x04: return LINE_HARD_RIGHT;  /* 001 只有右 */
    case 0x03: return LINE_LEFT;        /* 110 左+中 */
    case 0x06: return LINE_RIGHT;       /* 011 中+右 */
    case 0x02: return LINE_CENTER;      /* 010 只有中 */
    case 0x05: return LINE_CROSS;       /* 101 左右压线中间没压：按横线处理（接缝 / 十字边缘） */
    default:   return LINE_LOST;
    }
}

int line_error_q(sensor_mask_t mask)
{
    int sum;
    int cnt;

    sum = 0;
    cnt = 0;

    if (g_sensor_count == 2) {
        if (mask & 0x01) { sum += W_LEFT;  cnt++; }
        if (mask & 0x02) { sum += W_RIGHT; cnt++; }
        if (cnt == 0) return 0;
        return sum / cnt;
    }

    if (mask & SENSOR_LEFT)  { sum += W_LEFT;  cnt++; }
    if (mask & SENSOR_MID)   { sum += W_MID;   cnt++; }
    if (mask & SENSOR_RIGHT) { sum += W_RIGHT; cnt++; }

    if (cnt == 0) {
        return 0;                        /* 000：调用方必须先 classify */
    }
    return sum / cnt;
}
