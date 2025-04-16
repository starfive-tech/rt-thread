/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-03-14         Walker Chen	first version
 */

#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <riscv_io.h>

#include "board.h"
#include "hal_uart.h"

#include <stdio.h>
#include "sbi.h"

static int32_t uart_set_lcr(uart_regs_t *regs, uint8_t databits,
				uint8_t parity, uint8_t stopbits)
{
	uint32_t lcr = 0;
	int32_t ret = 0;

	switch (databits) {
	case UART_WORD_LENGTH_5:
		lcr |= UART_LCR_WLEN5;
		break;
	case UART_WORD_LENGTH_6:
		lcr |= UART_LCR_WLEN6;
		break;
	case UART_WORD_LENGTH_7:
		lcr |= UART_LCR_WLEN7;
		break;
	case UART_WORD_LENGTH_8:
		lcr |= UART_LCR_WLEN8;
		break;
	default:
		ret = -1;
		break;
	}

	switch (parity) {
	case UART_PARITY_ODD:
	case UART_PARITY_EVEN:
		lcr |= UART_LCR_PARITY;
		lcr |= ((parity) << 4);
		break;
	case UART_PARITY_NONE:
		lcr &= ~UART_LCR_PARITY;
		break;
	default:
		ret = -1;
		break;
	}

	if (stopbits > UART_STOPBITS_1)
		lcr |= UART_LCR_STOP;

	regs->lcr = lcr;

	return ret;
}

static int32_t uart_set_baudrate(uart_regs_t *regs, uint32_t clkrate,
                                uint32_t baudrate)
{
	uint32_t bdiv;

	rt_kprintf("uart_set_baudrate: clkrate = %d\n", clkrate);

	bdiv = (clkrate + 8 * baudrate) / (16 * baudrate);

	regs->lcr |= UART_LCR_DLAB;
	regs->dll = bdiv & 0xff;
	regs->dlh = (bdiv >> 8) & 0xff;

	regs->lcr &= ~(UART_LCR_DLAB);
	regs->mcr = 0x0;

	return 0;
}

int hal_uart_init(uart_regs_t *regs, const struct hal_uart_config *config)
{
	uint32_t val;
	uint32_t in_freq;

	rt_kprintf("hal_uart_configure\n");

	/* Disable all interrupts */
	regs->ier = 0x0;

	if (regs < (void *)0x12000000)
		in_freq = 24000000;
	else
		in_freq = 59400000;
	uart_set_baudrate(regs, in_freq, config->baudrate);

	uart_set_lcr(regs, config->word_length, config->parity, config->stopbit);

	regs->fcr = UART_FCR_ENABLE_FIFO;

	/* Clear line status */
	val = regs->lsr;

	/* Read receive buffer */
	val = regs->rbr;

	/* Set scratchpad */
	regs->scr = 0x0;

	return RT_EOK;
}

void hal_uart_enable_irq(uart_regs_t *regs)
{
	regs->ier |= UART_IER_RDI;
}

void hal_uart_disable_irq(uart_regs_t *regs)
{
	regs->ier = 0x0;
}

void hal_uart_putc(uart_regs_t *regs, char c)
{
	while (!(regs->lsr & UART_LSR_THRE))
		;

	regs->thr = (uint32_t)c;
}

int hal_uart_get_string(uart_regs_t *regs, uint8_t *pdata, uint32_t cnt)
{
	int real_size = 0;

	while (cnt--) {
		if (regs->lsr & UART_LSR_DR) {
			*pdata++ = (uint8_t)regs->rbr;
			real_size++;
		}
	}

	return real_size;
}
