/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-05-15         Walker Chen	first version
 */

#include <stdio.h>
#include <string.h>
#include <riscv_io.h>

#include "hal_soc.h"
#include "jh7110.h"
#include "hal_wdt.h"

static unsigned long running;
static unsigned long running_saved;
static unsigned long sys_crg_base = SYS_CRG_BASE; 

void hal_watchdog_init(void)
{
	running = 0;
	running_saved = 0;
}

static void wdt_lock(wdt_regs_t *regs)
{
	regs->wdog_lock = 0x0;
}

static void wdt_unlock(wdt_regs_t *regs)
{
	regs->wdog_lock = 0x1ACCE551;
}

static void wdt_int_enable(wdt_regs_t *regs, int enable)
{
	if (enable)
		regs->wdog_control |= WDT_INT_INTEN;
	else
		regs->wdog_control &= ~WDT_INT_INTEN;
}

static void wdt_reset_enable(wdt_regs_t *regs, int enable)
{
	if (enable)
		regs->wdog_control |= WDT_INT_RESEN;
	else
		regs->wdog_control &= ~WDT_INT_RESEN;
}

static void wdt_set_load_val(wdt_regs_t *regs, uint32_t val)
{
	regs->wdog_load = val;
}

static void sys_wdt_enable(void)
{
	/* setting clock */
	sys_setbits(sys_crg_base + CLK_WDT_APB, HAL_BIT(31));
	sys_setbits(sys_crg_base + CLK_WDT_CORE, HAL_BIT(31));

	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, WDT_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, WDT_RST_CORE_MASK, 0);
}

static void sys_wdt_disable(void)
{
	/* setting reset */
	sys_setbits(sys_crg_base + SYS_CRG_RESET3, WDT_RST_APB_MASK);
	sys_setbits(sys_crg_base + SYS_CRG_RESET3, WDT_RST_CORE_MASK);

	/* setting clock */
	sys_clrbits(sys_crg_base + CLK_WDT_APB, HAL_BIT(31));
	sys_clrbits(sys_crg_base + CLK_WDT_CORE, HAL_BIT(31));
}

void hal_watchdog_stop(wdt_regs_t *regs)
{
	wdt_unlock(regs);
	wdt_reset_enable(regs, 0);
	wdt_int_enable(regs, 0);
	wdt_lock(regs);

	sys_wdt_disable();
}

void hal_watchdog_start(wdt_regs_t *regs, uint32_t timeout_sec)
{
	uint32_t clk = JH7110_PLL_OSC_RATE;

	sys_wdt_enable();
	wdt_unlock(regs);

	wdt_int_enable(regs, 0);
	wdt_reset_enable(regs, 0);
	wdt_set_load_val(regs, WDT_SEC_TO_COUNT(timeout_sec, clk));
	wdt_int_enable(regs, 1);
	wdt_reset_enable(regs, 1);

	wdt_lock(regs);
}

void hal_watchdog_keepalive(wdt_regs_t *regs, uint32_t timeout_sec)
{
	uint32_t clk = JH7110_PLL_OSC_RATE;
	wdt_unlock(regs);
	
	regs->wdog_int_clr = 1;
	wdt_set_load_val(regs, WDT_SEC_TO_COUNT(timeout_sec, clk));

	wdt_lock(regs);
}

void hal_watchdog_clr_status(wdt_regs_t *regs)
{
	wdt_unlock(regs);
	regs->wdog_int_clr = 1;
	wdt_lock(regs);
}
