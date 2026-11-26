/**
 * @file    lift.h
 * @brief   第 5 台 ZDT 升降电机脉冲驱动（STEP=PD12/TIM4_CH1，DIR=PD13）
 */

#ifndef LIFT_H
#define LIFT_H

#include <stdint.h>

void lift_init(void);
void lift_set_dir(uint8_t up);
void lift_start(uint32_t hz);
void lift_stop(void);
void lift_move_steps(uint32_t steps, uint32_t hz);
void lift_test_run(void);

#endif /* LIFT_H */
