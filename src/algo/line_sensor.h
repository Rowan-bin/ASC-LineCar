/*
 * line_sensor.h —— 3 路红外探头的判定与偏差
 *
 * 纯逻辑层：不碰任何寄存器，PC 上可直接编译测试。
 *
 * ------------------------------------------------------------------
 * 【方向约定 —— 全项目最容易搞反的地方，仔细看】
 *
 *   探头从左到右排列：   [左 L]   [中 M]   [右 R]
 *
 *   车头偏右时，黑线落在车的左边  ->  左探头压线  ->  需要【左转】修正
 *   车头偏左时，黑线落在车的右边  ->  右探头压线  ->  需要【右转】修正
 *
 *   本文件所有"方向"命名统一表示【需要转向的方向】，不是偏移方向：
 *     LINE_LEFT  = 需要左转        error < 0
 *     LINE_RIGHT = 需要右转        error > 0
 * ------------------------------------------------------------------
 */
#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

/* 探头位掩码：bit0=左 bit1=中 bit2=右，置 1 表示压线 */
typedef unsigned char sensor_mask_t;

#define SENSOR_LEFT   0x01
#define SENSOR_MID    0x02
#define SENSOR_RIGHT  0x04
#define SENSOR_ALL    0x07

/* 循迹状态。判定优先级：极端 -> 一般（顺序反了会误判） */
typedef enum {
    LINE_LOST = 0,     /* 000 全白：丢线 */
    LINE_CENTER,       /* 010 只有中间压线：居中 */
    LINE_LEFT,         /* 110 左+中：需要小幅左转 */
    LINE_RIGHT,        /* 011 中+右：需要小幅右转 */
    LINE_HARD_LEFT,    /* 100 只有左：需要大幅左转 */
    LINE_HARD_RIGHT,   /* 001 只有右：需要大幅右转 */
    LINE_CROSS         /* 111 全黑：横线（十字 / 起终点） */
} line_state_t;

/*
 * ⚠️ 101（左右压线、中间没压）【不算十字】，按 LINE_LOST 处理。
 * 2026-12-16 Codex 异常注入实测：直道误读一次 101（仅 10ms）就会让
 * 状态机多计一次十字 -> 提前进入"第 2 次十字"-> 提前 3.8 秒停在错误路段。
 * 正常通过十字时探头排是同时进出横线的，不该出现 101；
 * 出现 101 只可能是接缝、脏污或毛刺，当丢线处理最安全。
 */

/* 偏差标度：1000 = 满偏（只有最外侧一路压线） */
#define LINE_ERR_FULL  1000

/*
 * 探头数量：2 或 3。
 *   3 路：bit0=左 bit1=中 bit2=右
 *   2 路：bit0=左 bit1=右（骑线布局，两探头跨在线两侧，线在中间时两路都压）
 *
 * 【为什么留 2 路】仿真对比用：2 路罚时 4s，比 3 路省 2s（一圈才 12.7s，占 11%）。
 *   但 2 路识别不了十字（没有"全黑"判据），终点只能靠整圈里程，
 *   误差按里程比例放大 -> 无编码器时停车无解。详见 docs/08-开发日志.md。
 */
void line_sensor_set_count(int n);
int  line_sensor_get_count(void);

/*
 * 原始电平 -> 掩码。
 *   raw          bit0=左 bit1=中 bit2=右 的原始引脚电平
 *   active_level 压线时的电平（config.h 的 SENSOR_ACTIVE_LEVEL，0=低电平压线）
 */
sensor_mask_t sensor_mask_from_raw(unsigned char raw, unsigned char active_level);

/* 掩码 -> 状态 */
line_state_t line_classify(sensor_mask_t mask);

/*
 * 掩码 -> 加权偏差，单位 1/1000。
 *   负 = 需要左转，正 = 需要右转，0 = 居中
 *   3 路：左权 -1000 / 中权 0 / 右权 +1000，按压线数量取平均
 *   2 路：左 -1000 / 右 +1000，两路都压线时为 0
 *
 * ⚠️ 3 路 mask 为 000 或 111 时返回 0 —— 调用方【必须先 classify】，
 *    不能直接把 LINE_CROSS / LINE_LOST 的 0 当成"居中"去控车。
 */
int line_error_q(sensor_mask_t mask);

#endif /* LINE_SENSOR_H */
