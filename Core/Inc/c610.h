/**
 * @file    c610.h
 * @brief   RoboMaster C610 电调 + M2006 电机驱动（CAN2，1M，标准帧）
 *
 * C610 协议：
 *   发：标准帧 0x200（电机 1~4）/ 0x1FF（电机 5~8），4 个 int16 大端电流
 *   收：标准帧 0x201 + (id-1)，8 字节：
 *       [0:1] 编码器 ecd (0~8191)
 *       [2:3] 转速 rpm (int16)
 *       [4:5] 实际电流 (int16)
 *       [6]   温度
 *
 * M2006 P36：36:1 减速，编码器 8192/转子圈。
 *   输出轴角度 = 累计 ecd / (8192*36) * 360°
 */

#ifndef C610_H
#define C610_H

#include <stdint.h>

typedef struct
{
    uint8_t  id;            /* 1~8 */
    uint16_t ecd;           /* 最新编码器值 0~8191 */
    int16_t  speed_rpm;     /* 转子转速 */
    int16_t  current;       /* 实际电流 */
    uint8_t  temp;
    int32_t  total_ecd;     /* 多圈累计 ecd（带方向符号修正） */
    float    angle_deg;     /* 输出轴角度（度） */
    uint32_t last_rx_ms;
    uint32_t rx_count;
    uint8_t  online;
} c610_t;

extern c610_t g_c610;

/** @brief 初始化 C610（只发 0 电流，不初始化 CAN2；调用前先 dm_imu_can2_init(1M)） */
void c610_init(uint8_t id);

void c610_set_current(int16_t current);
void c610_poll(void);
void c610_reset_angle(void);

float c610_output_deg(void);
float c610_output_rpm(void);
uint8_t c610_online(void);

/** @brief 测试：M2006 输出轴正转 2 圈（720°），带位置闭环 */
void c610_test_run(void);

/** @brief 初始化 CAN2/C610，回 0 端，再转到指定角度；成功返回 1 */
uint8_t c610_move_deg(float deg);

#endif /* C610_H */
