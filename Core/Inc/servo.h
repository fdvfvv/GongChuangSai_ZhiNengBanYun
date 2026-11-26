/**
 * @file    servo.h
 * @brief   A 板 PWM 口舵机驱动（50Hz，500~2500us）
 */

#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

void servo_init(void);
void servo_set_us(uint16_t us);
void servo_set_angle(float deg);
void servo_test_run(void);

#endif /* SERVO_H */
