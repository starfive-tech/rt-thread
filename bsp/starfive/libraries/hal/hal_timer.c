/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-05-12         Walker Chen	first version
 */

#include <stdio.h>
#include <string.h>
#include <riscv_io.h>

#include "hal_soc.h"
#include "hal_io.h"
#include "hal_timer.h"

#define CRG_BASE	0x13020000
#define TIMER0_CTRL	0x1f4

void hal_timer_enable(timer_regs_t *regs, uint8_t enable)
{
	if (enable)
		regs->enable_reg = 1;
	else
		regs->enable_reg = 0;
}

void hal_timer_set_mode(timer_regs_t *regs, uint32_t run_mode)
{
	regs->control = run_mode;
}

void hal_timer_set_value(timer_regs_t *regs, uint32_t val)
{
	regs->load_reg = val;
}

static void timer_set_reload_value(timer_regs_t *regs, uint32_t val)
{
	regs->reload_reg = val;
}

void hal_timer_clear_int_status(timer_regs_t *regs)
{
	regs->interrupt_clr = 1;
}

static void timer_int_enable(timer_regs_t *regs)
{
	regs->interrupt_mask = 0;
}

static void timer_int_disable(timer_regs_t *regs)
{
	regs->interrupt_mask = 1;
}

static void sys_timer_clock_enable(int id)
{
	unsigned long sys_crg_base;

	sys_crg_base = CRG_BASE;

	switch (id) {
	case 0:
		sys_setbits(sys_crg_base + TIMER0_CTRL, HAL_BIT(31));
		break;
	}
}

void hal_timer_set(timer_regs_t *regs, uint32_t id, struct stf_timer_cfg *cfg)
{
	//uint32_t irq = sys_timer_get_irq(id);
	hal_timer_enable(regs, 0);
	hal_timer_set_mode(regs, cfg->run_mode);
	hal_timer_set_value(regs, cfg->count);
	timer_int_disable(regs);
	timer_set_reload_value(regs, cfg->count);
	sys_timer_clock_enable(0);

	if (cfg->int_en) {
		// Set timer interrupt.
		timer_int_enable(regs);
	} else {
		timer_int_disable(regs);
	}
}

void hal_timer_start(timer_regs_t *regs)
{
	hal_timer_enable(regs, 1);
}

void hal_timer_stop(timer_regs_t *regs, uint32_t id)
{
//	int irq = sys_timer_get_irq(id);

	timer_int_disable(regs);
	hal_timer_enable(regs, 0);
	hal_timer_clear_int_status(regs);

/*	
	irq = sys_timer_get_irq(id);
	sys_irq_disable(irq);
*/
}

uint32_t hal_timer_get_val(timer_regs_t *regs)
{
    return regs->timer_value;
}
