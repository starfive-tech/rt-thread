/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#ifndef __DRV_UART_H__
#define __DRV_UART_H__

//#include "riscv_io.h"

struct uart_config {
	struct rt_serial_device serial;
	void *priv;
};

struct uart_8250_data {
    uint32_t hw_base;
    void *remap_base;
    uint32_t irqno;
    uint32_t uart8250_in_freq;
    uint32_t uart8250_baudrate;
    uint32_t uart8250_reg_width;
    uint32_t uart8250_reg_shift;
    uint8_t index;
    uint8_t is_console;
    uint8_t pinctrl;
};

void rt_hw_uart_start_rx_thread(void);
int rt_hw_uart_init(void);
int rt_console_uart_init(void);
int get_uart_config_num();
struct uart_8250_data *get_uart_config(int i);

#endif /* __DRV_UART_H__ */
