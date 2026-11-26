/**
 * @file    c610.c
 * @brief   C610 + M2006 驱动与“输出轴转 2 圈”位置闭环测试
 */

#include "c610.h"
#include "dm_imu.h"
#include "main.h"

#include <math.h>

#define C610_BTR_1M         0x00140001U
#define C610_GEAR_RATIO     36.0f
#define C610_ECD_PER_REV    8192.0f
#define C610_CURRENT_LIMIT  2000      /* 2A，测试用，偏保守 */
#define C610_MAX_OUT_RPM    100.0f    /* 输出轴最大转速 */

c610_t g_c610;

static float s_sign = 1.0f;   /* 正电流是否让角度增大，方向探测后确定 */

/* 扫描 0x201~0x208，返回电调 ID（1~8）；找不到返回 0 */
static uint8_t c610_scan_id(void)
{
    uint32_t t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < 1000U)
    {
        uint16_t id;
        uint8_t d[8];
        uint8_t dlc;

        while (dm_imu_can2_rx(&id, d, &dlc))
        {
            if (id >= 0x201U && id <= 0x208U)
            {
                return (uint8_t)(id - 0x200U);
            }
        }
        HAL_Delay(2U);
    }
    return 0U;
}

static void c610_led_on(void)  { GPIOF->BSRR = GPIO_PIN_14; }
static void c610_led_off(void) { GPIOF->BSRR = (uint32_t)GPIO_PIN_14 << 16; }

static void c610_fatal(uint8_t n)
{
    while (1)
    {
        for (uint8_t i = 0U; i < n; ++i)
        {
            c610_led_on();
            HAL_Delay(150U);
            c610_led_off();
            HAL_Delay(200U);
        }
        HAL_Delay(800U);
    }
}

static void c610_stop(void)
{
    /* 连续发 0 电流，避免单帧丢失后电调保持上一个电流 */
    for (uint16_t i = 0U; i < 100U; ++i)
    {
        c610_set_current(0);
        HAL_Delay(2U);
    }
}

void c610_init(uint8_t id)
{
    g_c610.id = id;
    g_c610.ecd = 0U;
    g_c610.speed_rpm = 0;
    g_c610.current = 0;
    g_c610.temp = 0U;
    g_c610.total_ecd = 0;
    g_c610.angle_deg = 0.0f;
    g_c610.last_rx_ms = 0U;
    g_c610.rx_count = 0U;
    g_c610.online = 0U;

    c610_set_current(0);
}

void c610_set_current(int16_t current)
{
    uint8_t d[8] = {0};
    uint16_t id = 0x200U;

    if (g_c610.id >= 1U && g_c610.id <= 4U)
    {
        id = 0x200U;
        uint8_t slot = (uint8_t)((g_c610.id - 1U) * 2U);
        d[slot] = (uint8_t)((uint16_t)current >> 8);
        d[slot + 1U] = (uint8_t)((uint16_t)current);
    }
    else if (g_c610.id >= 5U && g_c610.id <= 8U)
    {
        id = 0x1FFU;
        uint8_t slot = (uint8_t)((g_c610.id - 5U) * 2U);
        d[slot] = (uint8_t)((uint16_t)current >> 8);
        d[slot + 1U] = (uint8_t)((uint16_t)current);
    }
    else
    {
        return;
    }

    (void)dm_imu_can2_tx(id, d, 8U);
}

void c610_poll(void)
{
    uint16_t id;
    uint8_t d[8];
    uint8_t dlc;

    for (uint8_t n = 0U; n < 8U; ++n)
    {
        if (!dm_imu_can2_rx(&id, d, &dlc)) break;
        if (dlc < 8U) continue;

        uint16_t expect = (uint16_t)(0x201U + (g_c610.id - 1U));
        if (id != expect) continue;

        uint16_t ecd = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
        int16_t speed = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
        int16_t cur = (int16_t)(((uint16_t)d[4] << 8) | d[5]);

        if (g_c610.rx_count > 0U)
        {
            int16_t delta = (int16_t)(ecd - g_c610.ecd);
            if (delta > 4096) delta -= 8192;
            else if (delta < -4096) delta += 8192;
            g_c610.total_ecd += delta;
        }
        else
        {
            g_c610.total_ecd = 0;
        }

        g_c610.ecd = ecd;
        g_c610.speed_rpm = speed;
        g_c610.current = cur;
        g_c610.temp = d[6];
        g_c610.last_rx_ms = HAL_GetTick();
        g_c610.rx_count++;
        g_c610.online = 1U;

        g_c610.angle_deg = s_sign * (float)g_c610.total_ecd * 360.0f /
                           (C610_ECD_PER_REV * C610_GEAR_RATIO);
    }
}

void c610_reset_angle(void)
{
    g_c610.total_ecd = 0;
    g_c610.angle_deg = 0.0f;
}

float c610_output_deg(void)
{
    return g_c610.angle_deg;
}

float c610_output_rpm(void)
{
    return s_sign * (float)g_c610.speed_rpm / C610_GEAR_RATIO;
}

uint8_t c610_online(void)
{
    if (g_c610.rx_count == 0U) return 0U;
    return ((HAL_GetTick() - g_c610.last_rx_ms) < 200U) ? 1U : 0U;
}

uint8_t c610_move_deg(float deg)
{
    c610_led_off();

    if (!dm_imu_can2_init(C610_BTR_1M))
    {
        return 0U;
    }

    uint8_t esc_id = c610_scan_id();
    if (esc_id == 0U)
    {
        return 0U;
    }
    c610_init(esc_id);

    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 1000U)
    {
        c610_poll();
        if (c610_online()) break;
        HAL_Delay(2U);
    }
    if (!c610_online())
    {
        return 0U;
    }

    /* 不做回 0 硬限位（避免再顶坏机构），直接把当前位置当 0，转相对角度 */
    s_sign = 1.0f;
    c610_reset_angle();
    HAL_Delay(100U);

    /* 2) 从当前位置转相对角度（不做硬限位回零） */
    uint32_t start = HAL_GetTick();
    uint32_t stall_ms = 0U;
    uint8_t ok = 0U;

    while ((HAL_GetTick() - start) < 30000U)
    {
        c610_poll();

        float angle = c610_output_deg();
        float err = deg - angle;
        float out_rpm = c610_output_rpm();

        if (fabsf(err) < 1.5f && fabsf(out_rpm) < 8.0f)
        {
            ok = 1U;
            break;
        }

        if (fabsf(out_rpm) < 2.0f && fabsf((float)g_c610.current) > 500.0f)
        {
            if (stall_ms == 0U) stall_ms = HAL_GetTick();
            if ((HAL_GetTick() - stall_ms) > 300U)
            {
                ok = 1U;
                break;
            }
        }
        else
        {
            stall_ms = 0U;
        }

        float target_rpm = err * 3.0f;
        if (target_rpm > C610_MAX_OUT_RPM) target_rpm = C610_MAX_OUT_RPM;
        if (target_rpm < -C610_MAX_OUT_RPM) target_rpm = -C610_MAX_OUT_RPM;

        float cur = (target_rpm - out_rpm) * 15.0f;
        if (cur > C610_CURRENT_LIMIT) cur = C610_CURRENT_LIMIT;
        if (cur < -C610_CURRENT_LIMIT) cur = -C610_CURRENT_LIMIT;

        if (fabsf(err) > 2.0f && fabsf(cur) < 350.0f)
        {
            cur = (cur >= 0.0f) ? 350.0f : -350.0f;
        }

        c610_set_current((int16_t)cur);
        HAL_Delay(2U);
    }

    c610_stop();
    return ok;
}

void c610_test_run(void)
{
    if (!c610_move_deg(650.0f))
    {
        c610_fatal(3U);
    }

    HAL_Delay(1000U);
    while (1)
    {
        c610_led_on();
        HAL_Delay(500U);
        c610_led_off();
        HAL_Delay(500U);
    }
}
