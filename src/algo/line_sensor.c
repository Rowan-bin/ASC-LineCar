/*
 * line_sensor.c —— 3 路红外探头判定与加权偏差
 * 纯逻辑，零寄存器访问。
 */
#include "line_sensor.h"

/* 加权偏差：左=-1000（需左转），中=0，右=+1000（需右转） */
#define W_LEFT   (-LINE_ERR_FULL)
#define W_MID    (0)
#define W_RIGHT  (LINE_ERR_FULL)

sensor_mask_t sensor_mask_from_raw(unsigned char raw, unsigned char active_level)
{
    unsigned char m;

    m = (unsigned char)(raw & SENSOR_ALL);
    if (active_level == 0) {
        m = (unsigned char)(~m);          /* 低电平压线 -> 取反 */
    }
    return (sensor_mask_t)(m & SENSOR_ALL);
}

line_state_t line_classify(sensor_mask_t mask)
{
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

    if (mask & SENSOR_LEFT)  { sum += W_LEFT;  cnt++; }
    if (mask & SENSOR_MID)   { sum += W_MID;   cnt++; }
    if (mask & SENSOR_RIGHT) { sum += W_RIGHT; cnt++; }

    if (cnt == 0) {
        return 0;                        /* 000：调用方必须先 classify */
    }
    return sum / cnt;
}
