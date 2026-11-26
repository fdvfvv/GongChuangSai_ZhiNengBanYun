/**
 * @file    uart_test.h
 * @brief   OpenMV 串口接收测试：USART3(PD8/PD9) + USART6(PG9/PG14)
 */

#ifndef UART_TEST_H
#define UART_TEST_H

#include <stdint.h>

extern volatile uint32_t g_uart3_rx;
extern volatile uint32_t g_uart6_rx;
extern volatile uint8_t  g_uart3_last;
extern volatile uint8_t  g_uart6_last;
extern volatile uint8_t  g_uart6_buf[128];
extern volatile uint16_t g_uart6_len;
extern volatile uint16_t g_uart6_frame_len;
extern volatile uint8_t  g_uart6_ready;

/* 解析后的顺序：最多 8 个 */
extern volatile uint16_t g_scan_vals[8];
extern volatile uint8_t  g_scan_n;
extern volatile uint8_t  g_scan_ready;

void uart_test_run(void);

#endif /* UART_TEST_H */
