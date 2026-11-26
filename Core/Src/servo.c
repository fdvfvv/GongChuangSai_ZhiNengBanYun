/**
 * @file    servo.c
 * @brief   A 板 PWM 口（PA0 / TIM2_CH1）驱动舵机
 *
 * 时基：HSI 16MHz -> APB1 16MHz -> TIM2 16MHz
 *   PSC = 15  -> 1MHz 计数，1us = 1 count
 *   ARR = 19999 -> 20ms = 50Hz
 *   CCR = 500~2500 -> 0.5~2.5ms 脉宽
 */

#include "servo.h"
#include "main.h"

void servo_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);

    TIM2->PSC = 15U;          /* 16MHz / 16 = 1MHz */
    TIM2->ARR = 19999U;       /* 20ms period -> 50Hz */
    TIM2->CCR1 = 1500U;       /* center 1.5ms */
    TIM2->CCMR1 = (TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2) | TIM_CCMR1_OC1PE;
    TIM2->CCER |= TIM_CCER_CC1E;
    TIM2->CR1 |= TIM_CR1_ARPE;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 |= TIM_CR1_CEN;
}

void servo_set_us(uint16_t us)
{
    if (us < 500U) us = 500U;
    if (us > 2500U) us = 2500U;
    TIM2->CCR1 = us;
}

void servo_set_angle(float deg)
{
    if (deg < 0.0f) deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    servo_set_us((uint16_t)(500.0f + deg * (2000.0f / 180.0f)));
}

void servo_test_run(void)
{
    /* 上电先回 0°，再转到 90°，方便观察“转盘转 90°” */
    servo_init();
    servo_set_angle(0.0f);
    HAL_Delay(1000U);
    servo_set_angle(90.0f);

    while (1)
    {
        GPIOF->BSRR = GPIO_PIN_14;
        HAL_Delay(300U);
        GPIOF->BSRR = (uint32_t)GPIO_PIN_14 << 16;
        HAL_Delay(300U);
    }
}
