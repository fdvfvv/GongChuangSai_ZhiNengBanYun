/**
 * @file    combo.c
 * @brief   组合测试：升降上 11cm -> 下 5cm -> M2006 转 100°
 *
 * 假设升降从最底端开始（请先手动放到最底端）。
 * M2006 会先回 0 端，再转到 100°。
 */

#include "combo.h"
#include "lift.h"
#include "c610.h"
#include "main.h"

void combo_test_run(void)
{
    GPIOF->BSRR = (uint32_t)GPIO_PIN_14 << 16;

    /* 1) 升降：从底部上升 11cm（11000 步），再下降 5cm（5000 步） */
    lift_init();
    lift_set_dir(1U);
    lift_move_steps(11000U, 2000U);
    HAL_Delay(500U);

    lift_set_dir(0U);
    lift_move_steps(5000U, 2000U);
    HAL_Delay(500U);

    /* 2) M2006：回 0 端，再转 100° */
    uint8_t ok = c610_move_deg(100.0f);

    /* 成功慢闪，失败快闪 */
    while (1)
    {
        GPIOF->BSRR = GPIO_PIN_14;
        HAL_Delay(ok ? 500U : 150U);
        GPIOF->BSRR = (uint32_t)GPIO_PIN_14 << 16;
        HAL_Delay(ok ? 500U : 200U);
    }
}
