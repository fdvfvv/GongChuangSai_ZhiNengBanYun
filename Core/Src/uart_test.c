/**
 * @file    uart_test.c
 * @brief   OpenMV 串口接收测试
 *
 * 同时监听两个常用口：
 *   USART3: PD8=TX, PD9=RX（A 板标 "UART" 的口）
 *   USART6: PG9=RX, PG14=TX（A 板 "USER串口"）
 *
 * 115200 8N1。收到任意字节：
 *   - 计数 +1
 *   - PF14 翻转一次（能看到灯闪）
 *   - 把字节原样回发（如果 OpenMV 的 RX 也接了，可以验证双向）
 */

#include "uart_test.h"
#include "main.h"

volatile uint32_t g_uart3_rx = 0;
volatile uint32_t g_uart6_rx = 0;
volatile uint8_t  g_uart3_last = 0;
volatile uint8_t  g_uart6_last = 0;
volatile uint8_t  g_uart6_buf[128] = {0};
volatile uint16_t g_uart6_len = 0;
volatile uint16_t g_uart6_frame_len = 0;
volatile uint8_t  g_uart6_ready = 0;

volatile uint16_t g_scan_vals[8] = {0};
volatile uint8_t  g_scan_n = 0;
volatile uint8_t  g_scan_ready = 0;

static uint8_t  s_tok[4];
static uint8_t  s_tok_len = 0;
static uint8_t  s_scan_active = 0;

static void uart_gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();

    /* USART3: PD8=TX, PD9=RX, AF7 */
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* USART6: PG9=RX, PG14=TX, AF8 */
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &gpio);
}

static void uart_hw_init(void)
{
    uart_gpio_init();

    /* 16MHz / 115200 ≈ 139 */
    USART3->BRR = 139U;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    /* 扫码模块 115200：16MHz / 115200 ≈ 139 */
    USART6->BRR = 139U;
    USART6->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    HAL_NVIC_SetPriority(USART3_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    HAL_NVIC_SetPriority(USART6_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
}

void USART3_IRQHandler(void)
{
    if ((USART3->SR & USART_SR_RXNE) != 0U)
    {
        uint8_t b = (uint8_t)(USART3->DR & 0xFFU);
        g_uart3_rx++;
        g_uart3_last = b;

        GPIOF->ODR ^= GPIO_PIN_14;

        while ((USART3->SR & USART_SR_TXE) == 0U) { }
        USART3->DR = b;
    }
    else if ((USART3->SR & USART_SR_ORE) != 0U)
    {
        (void)USART3->DR;
    }
}

void USART6_IRQHandler(void)
{
    if ((USART6->SR & USART_SR_RXNE) != 0U)
    {
        uint8_t b = (uint8_t)(USART6->DR & 0xFFU);
        g_uart6_rx++;
        g_uart6_last = b;

        /* 原始帧缓冲（含 0x00 分隔符），方便调试 */
        if (b == '\r' || b == '\n')
        {
            g_uart6_frame_len = g_uart6_len;
            g_uart6_ready = 1U;
            g_uart6_len = 0U;
        }
        else if (g_uart6_len < 127U)
        {
            g_uart6_buf[g_uart6_len++] = b;
        }

        /* 解析：连续 3 个数字为一组，倒序转成数值 */
        if (b >= '0' && b <= '9')
        {
            if (!s_scan_active)
            {
                s_scan_active = 1U;
                s_tok_len = 0U;
                g_scan_n = 0U;
                g_scan_ready = 0U;
            }
            if (s_tok_len < 3U)
            {
                s_tok[s_tok_len++] = b;
            }
        }
        else
        {
            if (s_tok_len == 3U)
            {
                uint16_t raw = (uint16_t)((s_tok[0] - '0') * 100U +
                                          (s_tok[1] - '0') * 10U +
                                          (s_tok[2] - '0'));
                if (g_scan_n < 8U)
                {
                    g_scan_vals[g_scan_n++] = raw;
                }
            }
            s_tok_len = 0U;

            if (g_scan_n >= 4U)
            {
                g_scan_ready = 1U;
                s_scan_active = 0U;
            }
        }

        GPIOF->ODR ^= GPIO_PIN_14;

        while ((USART6->SR & USART_SR_TXE) == 0U) { }
        USART6->DR = b;
    }
    else if ((USART6->SR & USART_SR_ORE) != 0U)
    {
        (void)USART6->DR;
    }
}

void uart_test_run(void)
{
    uart_hw_init();

    while (1)
    {
        /* 主循环空转，收数据由中断处理 */
        __NOP();
    }
}
