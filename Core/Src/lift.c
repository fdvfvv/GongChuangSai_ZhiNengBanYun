/**
 * @file    lift.c
 * @brief   升降脉冲测试：PD12 出 STEP（TIM4_CH1），PD13 出 DIR
 *
 * 时基：TIM4 16MHz -> PSC=15 -> 1MHz
 *   hz = 2000 -> ARR = 499，CCR = 250（50% 占空比）
 *   2000 步/s，16 细分（3200 步/圈）约 0.625 圈/s
 */

#include "lift.h"
#include "main.h"

/* DIR 电平：先按高电平=上升；如果实际往下走，改成 0 */
#define LIFT_DIR_UP_LEVEL   1U

/* 实测：2kHz 下约 6~7 秒到顶，行程约 130mm -> 约 100 步/mm */
#define LIFT_STEPS_PER_MM    100U
#define LIFT_TRAVEL_STEPS    13000U
#define LIFT_TEST_UP_STEPS   12000U   /* 12cm，留 1cm 余量 */

static void lift_led_on(void)  { GPIOF->BSRR = GPIO_PIN_14; }
static void lift_led_off(void) { GPIOF->BSRR = (uint32_t)GPIO_PIN_14 << 16; }

void lift_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    /* PD12 = TIM4_CH1 (AF2) */
    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* PD13 = DIR，普通推挽输出 */
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0;
    HAL_GPIO_Init(GPIOD, &gpio);

    lift_set_dir(1U);

    TIM4->PSC = 15U;          /* 16MHz / 16 = 1MHz */
    TIM4->ARR = 499U;         /* 默认 2kHz */
    TIM4->CCR1 = 250U;        /* 50% */
    TIM4->CCMR1 = (TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2) | TIM_CCMR1_OC1PE;
    TIM4->CCER |= TIM_CCER_CC1E;
    TIM4->CR1 |= TIM_CR1_ARPE;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 &= ~TIM_CR1_CEN;   /* 先不输出 */
}

void lift_set_dir(uint8_t up)
{
    if (up)
    {
        if (LIFT_DIR_UP_LEVEL) GPIOD->BSRR = GPIO_PIN_13;
        else                   GPIOD->BSRR = (uint32_t)GPIO_PIN_13 << 16;
    }
    else
    {
        if (LIFT_DIR_UP_LEVEL) GPIOD->BSRR = (uint32_t)GPIO_PIN_13 << 16;
        else                   GPIOD->BSRR = GPIO_PIN_13;
    }
}

void lift_start(uint32_t hz)
{
    if (hz < 100U) hz = 100U;
    if (hz > 100000U) hz = 100000U;

    uint32_t arr = (1000000U / hz) - 1U;
    if (arr < 3U) arr = 3U;
    if (arr > 0xFFFFU) arr = 0xFFFFU;

    TIM4->ARR = arr;
    TIM4->CCR1 = arr / 2U;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 |= TIM_CR1_CEN;
}

void lift_stop(void)
{
    TIM4->CR1 &= ~TIM_CR1_CEN;
    TIM4->CCR1 = 0U;
}

void lift_move_steps(uint32_t steps, uint32_t hz)
{
    if (hz < 100U) hz = 100U;
    uint32_t ms = (steps * 1000U) / hz;
    lift_start(hz);
    HAL_Delay(ms);
    lift_stop();
}

void lift_test_run(void)
{
    lift_led_off();
    lift_init();

    /* 1) 先从底部上升到 11cm（比之前 12.5cm 少一点） */
    lift_set_dir(1U);
    lift_move_steps(11000U, 2000U);
    HAL_Delay(500U);

    /* 2) 只下 3cm（不再下满 13cm） */
    lift_set_dir(0U);
    lift_move_steps(3000U, 2000U);
    HAL_Delay(1000U);

    /* 3) 再上 3cm 回到顶部附近 */
    lift_set_dir(1U);
    lift_move_steps(3000U, 2000U);

    while (1)
    {
        lift_led_on();
        HAL_Delay(500U);
        lift_led_off();
        HAL_Delay(500U);
    }
}
